#pragma once
// Linux SocketCAN 传输层（经典 CAN，标准帧，不使用 CAN FD）
#ifndef __linux__
#error "本程序基于 Linux SocketCAN，需要在 Linux 目标板上编译运行"
#endif

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace psmp {

using Clock = std::chrono::steady_clock;

// 通信层错误：无应答 / 总线异常 / 驱动器重启。属于“可重试”，不应让程序退出。
class LinkError : public std::runtime_error {
public:
    explicit LinkError(const std::string& what) : std::runtime_error(what) {}
};

struct Frame {
    uint32_t id = 0;
    uint8_t size = 0;
    std::array<uint8_t, 8> data{};
};

// dbg 命令控制是否打印原始报文
inline bool& debugRaw() {
    static bool enabled = false;
    return enabled;
}

inline std::string hex(uint32_t value, int digits = 0) {
    std::ostringstream out;
    out << "0x" << std::hex << std::uppercase << std::setw(digits) << std::setfill('0') << value;
    return out.str();
}

inline std::string frameText(const Frame& f) {
    std::ostringstream out;
    out << "ID " << hex(f.id, 3) << " [" << int(f.size) << "] ";
    for (unsigned i = 0; i < f.size; ++i) {
        out << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << int(f.data[i]) << ' ';
    }
    return out.str();
}

class CanBus {
public:
    virtual ~CanBus() = default;
    virtual void send(const Frame& frame) = 0;
    virtual bool receive(Frame& frame, int timeout_ms) = 0;
};

class SocketCan final : public CanBus {
public:
    explicit SocketCan(const std::string& interfaceName = "can0") {
        if (interfaceName.empty() || interfaceName.size() >= IFNAMSIZ)
            throw std::invalid_argument("CAN 接口名无效");
        iface_ = interfaceName;
        fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if (fd_ < 0) fail("socket");
        try {
            unsigned index = if_nametoindex(interfaceName.c_str());
            if (!index) fail("if_nametoindex（接口可能未 up）");
            sockaddr_can addr{};
            addr.can_family = AF_CAN;
            addr.can_ifindex = static_cast<int>(index);
            if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) fail("bind");
            // 只接收标准数据帧；SDO 客户端再按 COB-ID/索引/子索引过滤
            can_filter filter{};
            filter.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG;
            if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) < 0)
                fail("setsockopt");
        } catch (...) {
            ::close(fd_);
            fd_ = -1;
            throw;
        }
    }

    ~SocketCan() override {
        if (fd_ >= 0) ::close(fd_);
    }

    SocketCan(const SocketCan&) = delete;
    SocketCan& operator=(const SocketCan&) = delete;

    void send(const Frame& frame) override {
        if (frame.id > CAN_SFF_MASK || frame.size > 8)
            throw std::invalid_argument("非法的经典 CAN 帧");
        if (debugRaw()) std::cout << "[TX] " << frameText(frame) << '\n';
        can_frame native{};
        native.can_id = frame.id;
        native.can_dlc = frame.size;
        std::copy_n(frame.data.begin(), frame.size, native.data);
        const auto deadline = Clock::now() + std::chrono::milliseconds(300);
        while (true) {
            auto n = ::write(fd_, &native, sizeof(native));
            if (n == static_cast<ssize_t>(sizeof(native))) return;
            if (n >= 0) throw std::runtime_error("CAN 写入长度异常");
            if (errno == EINTR) {
                if (Clock::now() >= deadline) throw std::runtime_error("CAN 写被中断或超时");
                continue;
            }
            if (errno != EAGAIN && errno != EWOULDBLOCK && errno != ENOBUFS) fail("CAN 写入");
            if (Clock::now() >= deadline) {
                throw LinkError(
                    "CAN 发送队列超时：总线没有节点应答（未接电机 / CAN 线未接或接反 / 波特率不符 / "
                    "总线关闭 / 缺 120Ω 终端电阻）");
            }
            pollfd p{fd_, POLLOUT, 0};
            if (::poll(&p, 1, 10) < 0 && errno != EINTR) fail("CAN 写 poll");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    bool receive(Frame& frame, int timeout_ms) override {
        const auto deadline = Clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
        while (true) {
            int remaining = 0;
            if (timeout_ms > 0) {
                remaining = static_cast<int>(
                    std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now())
                        .count());
                remaining = std::max(0, remaining);
            }
            pollfd p{fd_, POLLIN, 0};
            int ready = ::poll(&p, 1, remaining);
            if (ready < 0) {
                if (errno == EINTR) return false;
                fail("CAN 接收 poll");
            }
            if (!ready) return false;
            if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                // 总线级错误（BUS-OFF、接口 down、ACK 错误等）会让 poll 报 POLLERR。
                // 这类错误在电机刚上电/掉电、或有另一个程序同时占用 SDO 时很常见，
                // 不应立刻判死刑：先把错误状态读走，接口还在就继续等，连续多次才报错。
                if (!ifaceUp())
                    throw LinkError("CAN 接口 " + iface_ +
                                    " 已断开，请执行：ip link set " + iface_ +
                                    " down; ip link set " + iface_ +
                                    " type can bitrate 1000000 restart-ms 100; ip link set " + iface_ +
                                    " up");
                can_frame drain{};
                ssize_t ignored = ::read(fd_, &drain, sizeof(drain));
                (void)ignored;
                if (++errStreak_ > 12)
                    throw LinkError(
                        "CAN 总线连续报错：检查波特率是否与电机一致（默认 1 Mbps）、CAN_H/CAN_L 是否接反、"
                        "终端电阻与共地是否正常");
                if (timeout_ms > 0 && Clock::now() >= deadline) return false;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            can_frame native{};
            auto n = ::read(fd_, &native, sizeof(native));
            errStreak_ = 0;
            if (n < 0) {
                if (errno == EINTR) return false;
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    if (Clock::now() >= deadline) return false;
                    continue;
                }
                fail("CAN 读取");
            }
            if (n != static_cast<ssize_t>(sizeof(native))) throw std::runtime_error("CAN 读取长度异常");
            if ((native.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) || native.can_dlc > 8) {
                if (Clock::now() >= deadline) return false;
                continue;
            }
            frame.id = native.can_id & CAN_SFF_MASK;
            frame.size = native.can_dlc;
            std::copy_n(native.data, 8, frame.data.begin());
            if (debugRaw()) std::cout << "[RX] " << frameText(frame) << '\n';
            return true;
        }
    }

private:
    [[noreturn]] static void fail(const char* what) {
        throw std::runtime_error(std::string(what) + ": " + std::strerror(errno));
    }

    // 通过 sysfs 判断接口是否还在（接口被 down 掉时 poll 会一直报 POLLERR|POLLHUP）
    bool ifaceUp() const {
        std::ifstream f("/sys/class/net/" + iface_ + "/operstate");
        if (!f) return true;  // 读不到就认为正常，交给上层超时处理
        std::string state;
        f >> state;
        return state == "up" || state == "unknown";
    }

    std::string iface_ = "can0";
    int errStreak_ = 0;
    int fd_ = -1;
};

}  // namespace psmp
