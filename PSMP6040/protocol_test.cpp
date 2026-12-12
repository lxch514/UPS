// 离线协议与流程测试：不接电机、不需要 CAN 硬件。
// 用一个内存中的“虚拟驱动器”模拟 SDO 应答与 CiA402 状态机，验证配置、使能、
// 正反转目标值、限速、停机、故障复位与位置模式握手。
// 编译：g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic protocol_test.cpp -o protocol_test -pthread
#include "cia402.hpp"

#include <cstdio>
#include <deque>
#include <iostream>
#include <map>
#include <string>

namespace {

int gFailures = 0;

void check(bool ok, const std::string& what) {
    std::cout << (ok ? "  [ OK ] " : "  [FAIL] ") << what << '\n';
    if (!ok) ++gFailures;
}

void checkThrows(const std::function<void()>& fn, const std::string& what) {
    try {
        fn();
    } catch (const std::exception&) {
        check(true, what);
        return;
    }
    check(false, what + "（应当抛出异常但没有）");
}

// 虚拟驱动器：只实现本程序用到的对象和状态机行为
class MockDrive : public psmp::CanBus {
public:
    explicit MockDrive(unsigned node) : node_(node) {
        set(0x6040, 0, 0, 2);   // 控制字
        set(0x6041, 0, 0x0040, 2);  // 状态字：switch on disabled
        set(0x603F, 0, 0, 2);   // 错误码
        set(0x6060, 0, 0, 1);   // 模式
        set(0x6061, 0, 0, 1);   // 模式显示
        set(0x6064, 0, 0, 4);   // 位置
        set(0x606C, 0, 0, 4);   // 速度
        set(0x607A, 0, 0, 4);
        set(0x607D, 1, 0xFFFF0001u, 4);  // -65535
        set(0x607D, 2, 65535, 4);
        set(0x607F, 0, 500000, 4);
        set(0x6080, 0, 4000, 4);
        set(0x6081, 0, 0, 4);
        set(0x6082, 0, 0, 4);
        set(0x6083, 0, 409600, 4);
        set(0x6084, 0, 409600, 4);
        set(0x6085, 0, 409600, 4);
        set(0x608F, 1, 10000, 4);
        set(0x608F, 2, 1, 4);
        set(0x6091, 1, 1, 4);
        set(0x6091, 2, 1, 4);
        set(0x60C5, 0, 0xFFFFFFFFu, 4);
        set(0x60C6, 0, 0xFFFFFFFFu, 4);
        set(0x60FF, 0, 0, 4);
        set(0x6067, 0, 10, 4);  // 到位窗口
        set(0x6042, 0, 0, 2);   // VM 目标速度
        set(0x6043, 0, 0, 2);   // VM 生效目标速度
        set(0x6044, 0, 0, 2);   // VM 实际速度
        set(0x6046, 1, 10, 4);  // VM 速度最小值
        set(0x6046, 2, 3000, 4);// VM 速度最大值
        set(0x6048, 1, 500, 4); // VM 加速度（rpm）
        set(0x6048, 2, 1, 2);   // VM 加速度（s）
        set(0x6049, 1, 500, 4); // VM 减速度（rpm）
        set(0x6049, 2, 1, 2);   // VM 减速度（s）
        set(0x605A, 0, 2, 2);
        set(0x605D, 0, 1, 2);
        set(0x6077, 0, 0, 2);
        set(0x2000, 0x0F, 6000, 2);
        set(0x2002, 0x01, 0, 2);
        set(0x2006, 0x0A, 4000, 2);
        set(0x2006, 0x0B, 4000, 2);
        set(0x2006, 0x12, 0, 2);  // 606C 单位：rpm
        set(0x200B, 0x02, 0, 2);
        set(0x200B, 0x15, 480, 2);
        set(0x200B, 0x16, 32, 2);
        set(0x200C, 0x02, node, 2);
        set(0x200C, 0x03, 8, 2);
        set(0x200C, 0x1B, 0, 2);  // 看门狗关闭
        set(0x1003, 0, 0, 1);
        set(0x1010, 0x01, 1, 4);
    }

    void send(const psmp::Frame& f) override {
        if (f.id == 0x600u + node_) handleSdo(f);
    }

    bool receive(psmp::Frame& f, int) override {
        if (tx_.empty()) return false;
        f = tx_.front();
        tx_.pop_front();
        return true;
    }

    // 测试辅助
    void injectFault(uint16_t code) {
        faultCode_ = code;
        state_ = 0x08;
        set(0x603F, 0, code, 2);
        set(0x1003, 1, code, 4);
        set(0x1003, 0, 1, 1);
        refreshStatus();
    }
    uint32_t get(uint16_t idx, uint8_t sub) const {
        auto it = od_.find(key(idx, sub));
        return it == od_.end() ? 0 : it->second;
    }
    uint16_t statusword() const { return uint16_t(get(0x6041, 0)); }
    bool isEnabled() const { return (statusword() & 0x006F) == 0x27; }
    int state() const { return state_; }

    void set(uint16_t idx, uint8_t sub, uint32_t value, unsigned size) {
        od_[key(idx, sub)] = value;
        size_[key(idx, sub)] = size;
    }

private:
    static uint32_t key(uint16_t idx, uint8_t sub) { return (uint32_t(idx) << 8) | sub; }


    void reply(uint8_t cmd, uint16_t idx, uint8_t sub, uint32_t value, unsigned size) {
        psmp::Frame r;
        r.id = 0x580u + node_;
        r.size = 8;
        r.data[0] = cmd;
        r.data[1] = uint8_t(idx & 0xFF);
        r.data[2] = uint8_t(idx >> 8);
        r.data[3] = sub;
        for (unsigned i = 0; i < size; ++i) r.data[4 + i] = uint8_t(value >> (8 * i));
        tx_.push_back(r);
    }

    void abort(uint16_t idx, uint8_t sub, uint32_t code) {
        psmp::Frame r;
        r.id = 0x580u + node_;
        r.size = 8;
        r.data[0] = 0x80;
        r.data[1] = uint8_t(idx & 0xFF);
        r.data[2] = uint8_t(idx >> 8);
        r.data[3] = sub;
        for (unsigned i = 0; i < 4; ++i) r.data[4 + i] = uint8_t(code >> (8 * i));
        tx_.push_back(r);
    }

    void handleSdo(const psmp::Frame& f) {
        uint16_t idx = uint16_t(f.data[1] | (f.data[2] << 8));
        uint8_t sub = f.data[3];
        uint8_t cmd = f.data[0];
        uint32_t value = 0;
        for (unsigned i = 0; i < 4; ++i) value |= uint32_t(f.data[4 + i]) << (8 * i);

        if (cmd == 0x40) {  // 读
            auto it = od_.find(key(idx, sub));
            if (it == od_.end()) {
                abort(idx, sub, 0x06020000);
                return;
            }
            unsigned size = size_[key(idx, sub)];
            uint8_t rcmd = size == 4 ? 0x43 : (size == 2 ? 0x4B : 0x4F);
            reply(rcmd, idx, sub, it->second, size);
            return;
        }
        if ((cmd & 0xE0) == 0x20) {  // 写
            unsigned size = 4u - ((cmd >> 2) & 3u);
            if (od_.find(key(idx, sub)) == od_.end()) {
                abort(idx, sub, 0x06020000);
                return;
            }
            writeObject(idx, sub, value, size);
            reply(0x60, idx, sub, 0, 0);
            return;
        }
        abort(idx, sub, 0x05040001);
    }

    void writeObject(uint16_t idx, uint8_t sub, uint32_t value, unsigned size) {
        if (idx == 0x6040) {
            control(uint16_t(value));
            return;
        }
        od_[key(idx, sub)] = value;
        size_[key(idx, sub)] = size;
        if (idx == 0x6060) {
            od_[key(0x6061, 0)] = value & 0xFF;
        }
        if (idx == 0x6042 && state_ == 0x27) {
            // 驱动器把接受的 6042h 反映到 6043h（生效目标速度）
            od_[key(0x6043, 0)] = value & 0xFFFF;
        }
        if (idx == 0x607A && state_ == 0x27) {
            // 由 0x3F 触发后到位，这里只记录目标
            od_[key(0x607A, 0)] = value;
        }
        refreshStatus();  // 目标速度一变，反馈立即跟随（虚拟驱动器不做斜坡）
    }

    void control(uint16_t cw) {
        od_[key(0x6040, 0)] = cw;
        if (cw & 0x0080) {  // 故障复位
            faultCode_ = 0;
            set(0x603F, 0, 0, 2);
            state_ = 0x40;
            ackBit12_ = false;
            arrive_ = false;
            refreshStatus();
            return;
        }
        if ((cw & 0x000F) == 0x0006) {
            if (state_ == 0x40 || state_ == 0x23) state_ = 0x21;
        } else if ((cw & 0x000F) == 0x0007) {
            if (state_ == 0x21) state_ = 0x23;
            else if (state_ == 0x27) state_ = 0x23;
        } else if ((cw & 0x000F) == 0x000F) {
            if (state_ == 0x21) state_ = 0x23;
            if (state_ == 0x23) state_ = 0x27;
        }
        if ((cw & 0x000F) == 0x0002 && state_ != 0x08) state_ = 0x07;
        if ((cw & 0x0100) && state_ == 0x27) {
            haltBit_ = true;
            od_[key(0x60FF, 0)] = 0;
        } else if (!(cw & 0x0100) && state_ == 0x27) {
            haltBit_ = false;
        }
        // PP 握手：bit4 上升沿触发出位
        bool bit4 = (cw & 0x0010) != 0;
        if (state_ == 0x27 && bit4 && !lastBit4_) {
            ackBit12_ = true;
            arrive_ = true;
            od_[key(0x6064, 0)] = od_[key(0x607A, 0)];
            if (cw & 0x0040) {  // 相对位置
                od_[key(0x6064, 0)] = od_[key(0x607A, 0)];
            }
        }
        if (state_ == 0x27 && !bit4) ackBit12_ = false;
        lastBit4_ = bit4;
        refreshStatus();
    }

    void refreshStatus() {
        uint16_t sw = state_;
        if (state_ == 0x08) sw = 0x0008;
        if (ackBit12_) sw |= 0x1000;
        if (arrive_ && state_ == 0x27) sw |= 0x0400;
        if (state_ == 0x27 || state_ == 0x23) sw |= 0x0010;
        od_[key(0x6041, 0)] = sw;
        // 速度反馈：使能且未暂停时等于目标速度
        uint32_t v = 0;
        if (state_ == 0x27 && !haltBit_) v = od_[key(0x60FF, 0)];
        od_[key(0x606C, 0)] = v;
        if (od_[key(0x6060, 0)] == 2) {  // VM：实际速度看 6044h
            uint32_t vm = 0;
            if (state_ == 0x27 && !haltBit_) vm = od_[key(0x6042, 0)] & 0xFFFFu;
            od_[key(0x6044, 0)] = vm;
        }
    }

    unsigned node_;
    std::map<uint32_t, uint32_t> od_;
    std::map<uint32_t, unsigned> size_;
    std::deque<psmp::Frame> tx_;
    int state_ = 0x40;
    uint16_t faultCode_ = 0;
    bool haltBit_ = false;
    bool lastBit4_ = false;
    bool ackBit12_ = false;
    bool arrive_ = false;
};

// 完全不回应的总线，用于验证“没接电机”时的错误处理
class SilentBus : public psmp::CanBus {
public:
    void send(const psmp::Frame&) override {}
    bool receive(psmp::Frame&, int) override { return false; }
};

}  // namespace

int main() {
    std::cout << "=== PSMP6040 控制逻辑离线测试（虚拟驱动器）===\n";

    MockDrive drive(1);
    psmp::Servo motor(drive, 1, 1.0, 50);

    std::cout << "\n[1] 单位换算与状态读取\n";
    motor.refreshUnits();
    check(std::abs(motor.units().unitsPerMotorTurn() - 10000.0) < 1e-9, "每电机圈 10000 用户单位");
    check(motor.units().velocityFromRpm(3000.0) == 500000, "3000 rpm 对应 60FFh=500000");
    check(motor.statusword() == 0x0040, "初始状态字为 0x0040");

    std::cout << "\n[2] 配置 PV 与使能\n";
    motor.configure(3, 600, 600);
    check(drive.get(0x6060, 0) == 3, "6060h 写入 3（PV）");
    check(drive.get(0x2002, 0x01) == 0, "2002h:01h 写入 0（CiA402 模式）");
    check(drive.get(0x6083, 0) == 100000, "6083h 加速度 600 rpm/s = 100000 UU/s^2");
    check(drive.get(0x6084, 0) == 100000, "6084h 减速度 600 rpm/s = 100000 UU/s^2");
    check(drive.get(0x60FF, 0) == 0, "使能前目标速度已清零");
    check(drive.state() == 0x23, "配置后处于 Switched on（失能）");
    motor.enable();
    check(drive.isEnabled(), "使能后进入 Operation enabled");
    check(drive.get(0x60FF, 0) == 0, "使能时目标速度为 0");

    std::cout << "\n[3] 正反转与限速\n";
    motor.setRpm(300);
    check(drive.get(0x60FF, 0) == 50000, "300 rpm 正转 -> 60FFh=50000");
    motor.setRpm(-300);
    check(drive.get(0x60FF, 0) == 0xFFFF3CB0u, "-300 rpm 反转 -> 60FFh=-50000");
    motor.setRpm(3000);
    check(drive.get(0x60FF, 0) == 500000, "3000 rpm -> 60FFh=500000");
    checkThrows([&] { motor.setRpm(3001); }, "3001 rpm 被拒绝（硬限 3000）");
    checkThrows([&] { motor.setRpm(-3200); }, "-3200 rpm 被拒绝");

    std::cout << "\n[4] 704 报文级限值（607Fh 收紧到 1500 rpm）\n";
    drive.set(0x607F, 0, 250000, 4);  // 1500 rpm
    motor.invalidateLimits();          // 外部直接改写限值对象后需失效缓存（否则最多 1 秒后自动过期）
    psmp::SpeedLimits lim = motor.speedLimits();
    check(std::abs(lim.positive - 1500.0) < 0.01, "算出允许转速 1500 rpm");
    checkThrows([&] { motor.setRpm(1600); }, "超过 607Fh 折算值被拒绝");
    drive.set(0x607F, 0, 500000, 4);
    checkThrows([&] { motor.sdo().read<uint16_t>(0x9999); }, "不存在的对象抛出 SDO 中止");

    std::cout << "\n[5] 停机与失能\n";
    motor.setRpm(600);
    motor.halt();
    check(drive.get(0x60FF, 0) == 0, "halt 后目标速度 0");
    check(drive.isEnabled(), "halt 后仍保持使能");
    motor.disable();
    check(drive.state() == 0x23, "失能后处于 Switched on");

    std::cout << "\n[6] 故障：报错 -> 拒绝运动 -> 复位 -> 重新控制\n";
    motor.enable();
    drive.injectFault(0x3220);
    check(motor.faultActive(), "可以读到故障位");
    check(motor.errorCode() == 0x3220, "603Fh = 0x3220（电源欠电压）");
    check(std::string(psmp::faultText(0x3220)).find("欠电压") != std::string::npos,
          "报警码可翻译为中文原因");
    auto list = motor.alarms();
    check(list.size() == 1 && list[0].code == 0x3220, "1003h 报警队列可读");
    checkThrows([&] { motor.setRpm(100); }, "故障时拒绝速度指令");
    motor.resetFault();
    check(!motor.faultActive(), "复位后故障位清除");
    check(motor.errorCode() == 0, "复位后 603Fh 归零");
    motor.configure(3, 600, 600);
    motor.enable();
    motor.setRpm(500);
    check(drive.get(0x60FF, 0) == 83333, "复位后可重新控制：500 rpm -> 60FFh=83333");

    std::cout << "\n[7] 轮廓位置模式\n";
    motor.disable();
    motor.configure(1, 600, 600);
    motor.enable();
    int32_t target = motor.units().positionFromDegrees(90);
    check(target == 2500, "90 度 = 2500 用户单位");
    checkThrows([&] { motor.moveAbsolute(70000, 16667, 1000); }, "超出 607Dh 软件限位被拒绝");
    motor.moveAbsolute(target, 16667, 2000);
    check(drive.get(0x6064, 0) == 2500, "位置模式走到 2500 UU");
    check(drive.get(0x6081, 0) == 16667, "6081h 轮廓速度 = 100 rpm");

    std::cout << "\n[8] VM 速度模式（6042h 目标速度 + 6048h/6049h 加减速）\n";
    motor.disable();
    motor.configure(2, 600, 600);
    check(drive.get(0x6060, 0) == 2, "6060h 写入 2（VM）");
    check(drive.get(0x6048, 1) == 600 && drive.get(0x6048, 2) == 1, "6048h 加速度 = 600 rpm / 1 s");
    check(drive.get(0x6049, 1) == 600 && drive.get(0x6049, 2) == 1, "6049h 减速度 = 600 rpm / 1 s");
    check(drive.get(0x6042, 0) == 0, "配置后 6042h 目标速度清零");
    motor.enable();
    check(drive.isEnabled(), "VM 模式使能成功");
    motor.setRpm(300);
    check(int16_t(drive.get(0x6042, 0)) == 300, "300 rpm 正转 -> 6042h=300");
    check(int16_t(drive.get(0x6043, 0)) == 300, "6043h 回读 300（驱动器已生效）");
    motor.setRpm(-150);
    check(int16_t(drive.get(0x6042, 0)) == -150, "-150 rpm 反转 -> 6042h=-150");
    checkThrows([&] { motor.setRpm(4000); }, "VM 超出 3000 rpm 硬限被拒绝");
    checkThrows([&] { motor.setRpm(5); }, "低于 6046h:01 最小值 10 rpm 被拒绝");
    motor.setRpm(300);
    motor.halt();
    check(std::abs(motor.motorRpm()) < 1e-9, "VM halt 后实际转速归零（读 6044h）");
    check(drive.isEnabled(), "halt 后仍保持使能");
    motor.disable();
    check(drive.state() == 0x23, "失能后 bit0~3 不全为 1，抱闸闭合");

    std::cout << "\n[9] 无应答时的行为\n";
    {
        SilentBus silent;
        psmp::Servo dead(silent, 5, 1.0, 30);
        checkThrows([&] { dead.statusword(); }, "无应答时抛出通信错误而不是崩溃");
    }

    std::cout << "\n=== " << (gFailures == 0 ? "全部通过" : std::to_string(gFailures) + " 项失败") << " ===\n";
    return gFailures == 0 ? 0 : 1;
}
