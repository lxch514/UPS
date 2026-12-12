#pragma once
// 立迈胜（NiMotion）一体化低压伺服 CANopen / CiA402 控制层
// 协议依据：LMS-C12-19011《一体化低压伺服电机 CANopen 通信用户手册》E06
// 单节点、单 SDO 客户端，非线程安全；运动函数为阻塞式。

#include "canbus.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace psmp {

// SDO 中止传输（对象不存在、只读、参数越界等）
class SdoAbort : public std::runtime_error {
public:
    uint32_t code;
    SdoAbort(uint16_t index, uint8_t sub, uint32_t c)
        : std::runtime_error("SDO 中止 " + hex(index, 4) + ":" + hex(sub, 2) + " 中止码 " + hex(c, 8)),
          code(c) {}
};

struct Alarm {
    uint32_t raw = 0;
    uint16_t code = 0;
    uint8_t reaction = 0;
    bool autoReset = false;
};

// 603Fh / 1003h 报警码 → 中文含义（手册 9.1 表 9-1）
inline const char* faultText(uint16_t code) {
    switch (code) {
        case 0x0000: return "无故障";
        case 0x2300: return "电机过流";
        case 0x2311: return "电机过载（警告，限转矩为额定值）";
        case 0x2312: return "电机堵转（暂停并锁轴）";
        case 0x3210: return "电源过电压";
        case 0x3220: return "电源欠电压";
        case 0x3211: return "过泄压值故障";
        case 0x3285: return "输出相故障";
        case 0x4210: return "温度过高报警";
        case 0x4220: return "温度过低报警";
        case 0x5080: return "驱动器故障";
        case 0x5540: return "Flash 操作故障";
        case 0x5541: return "Flash 初始化故障";
        case 0x5542: return "Flash 校验错误（警告）";
        case 0x5543: return "Flash 用户区无参数";
        case 0x5544: return "掉电位置存储异常（警告）";
        case 0x5545: return "掉电保存数据未存储上（警告）";
        case 0x6000: return "硬件初始化故障";
        case 0x6320: return "参数设置错误";
        case 0x6321: return "注册故障";
        case 0x7301: return "编码器电池低压故障";
        case 0x7302: return "编码器电池欠压报警（警告）";
        case 0x7303: return "编码器通信故障";
        case 0x7304: return "编码器多圈计数错误";
        case 0x7305: return "Z 脉冲故障";
        case 0x7306: return "编码器故障";
        case 0x7307: return "编码器警告";
        case 0x7309: return "编码器电池失效故障";
        case 0x7310: return "超速";
        case 0x7501: return "通信故障（通信看门狗超时）";
        case 0x7502: return "CAN 被动错误（警告）";
        case 0x7503: return "CAN 接收溢出（警告）";
        case 0x8610: return "原点回归超时";
        case 0x8611: return "位置超差";
        case 0x8613: return "软件限位错误（暂停并锁轴）";
        case 0x8614: return "限位开关错误（暂停并锁轴）";
        case 0x8615: return "曲线规划计算错误（警告）";
        case 0x8616: return "目标位置溢出";
        case 0x8617: return "曲线规划参数过小（忽略）";
        case 0x8700: return "同步故障";
        case 0xFF01: return "电机参数识别故障";
        case 0xFF02: return "不能执行的命令（警告）";
        case 0xFF05: return "STO_1 关闭失败";
        case 0xFF06: return "STO_1 使能失败";
        case 0xFF07: return "STO_2 关闭失败";
        case 0xFF08: return "STO_2 使能失败";
        case 0xFF09: return "STO 输入异常故障";
        case 0xFF0A: return "STO 使能状态";
        case 0xFF0B: return "非安全状态";
        case 0xFF0C: return "编码器校准超时";
        default: return "未在手册表中列出的报警码";
    }
}

// 常见故障的排查建议
inline const char* faultHint(uint16_t code) {
    switch (code) {
        case 0x3220: return "检查动力电源电压与容量、电源线压降、上电瞬间是否跌落";
        case 0x3210: return "减速太快或负载倒拖导致回馈，检查母线电容与制动电阻";
        case 0x7501: return "通信看门狗超时：确认程序在持续通信，或检查 200C:1Bh 设置";
        case 0x7502: return "总线无应答/干扰：检查 CANH-CANL 是否接反、120Ω 终端电阻、波特率是否 1M";
        case 0x7503: return "接收溢出：降低总线负载，检查是否有其它主站同时在发";
        case 0x2312: return "负载过重或速度过高，降低目标转速/加减速度后重试";
        case 0x2300: return "检查相间短路、电机线接触、加减速度是否过大";
        case 0x7301:
        case 0x7302:
        case 0x7309: return "多圈编码器电池电压低/失效，需更换电池并重新校零";
        case 0x8611: return "位置超差：增益过低或负载过大，检查 2008h 增益与限速";
        case 0x8613:
        case 0x8614: return "目标超出 607Dh 软件限位或触发限位开关，检查目标位置";
        case 0xFF09:
        case 0xFF0B: return "STO 输入异常：确认 STO1/STO2 均已接 +24V（若本型号有 STO 端子）";
        default: return nullptr;
    }
}

inline const char* stateName(uint16_t statusword) {
    // CiA402 状态表里 bit5 在部分状态下是“无关位”，个别驱动器（本机实测 0x0260）
    // 会在 Switch on disabled 时把 bit5 也置 1，因此先用不含 bit5 的掩码匹配前两个状态，
    // 再用含 bit5 的掩码匹配其余状态，避免误判成“未知状态”。
    switch (statusword & 0x004Fu) {
        case 0x00: return "未就绪（Not ready to switch on）";
        case 0x40: return "禁止启动（Switch on disabled，上电初始态，需 en）";
    }
    switch (statusword & 0x006Fu) {
        case 0x00: return "未就绪（Not ready to switch on）";
        case 0x40: return "禁止启动（Switch on disabled）";
        case 0x21: return "准备启动（Ready to switch on）";
        case 0x23: return "已启动（Switched on）";
        case 0x27: return "运行使能（Operation enabled）";
        case 0x07: return "快速停机（Quick stop active）";
        case 0x0F: return "故障反应（Fault reaction active）";
        case 0x08: return "故障（Fault）";
        default: return "未知状态";
    }
}

// 是否处于 Operation enabled（唯一“已使能、可接受运动指令”的状态）。
// 实测本机使能后状态字 0x0237，低 4 位是 0x7；0x0F 是“故障反应”，不是使能，
// 所以判断使能一律用 0x6F 掩码，绝不能用 (sw & 0x0F) == 0x0F。
inline bool operationEnabled(uint16_t statusword) { return (statusword & 0x006Fu) == 0x0027u; }

// 抱闸是否松开：手册 7.3，驱动器离开 Operation enabled 即关闭抱闸输出。
inline bool brakeReleased(uint16_t statusword) { return operationEnabled(statusword); }

class SdoClient {
public:
    SdoClient(CanBus& bus, unsigned node = 1, int timeout_ms = 300)
        : bus_(bus), node_(static_cast<uint8_t>(node)), timeout_(timeout_ms) {
        if (node < 1 || node > 127) throw std::invalid_argument("CANopen 节点号必须在 1..127");
        if (timeout_ms <= 0) throw std::invalid_argument("SDO 超时必须大于 0");
    }

    unsigned node() const { return node_; }
    void setNode(unsigned node) {
        if (node < 1 || node > 127) throw std::invalid_argument("CANopen 节点号必须在 1..127");
        node_ = static_cast<uint8_t>(node);
    }
    int timeoutMs() const { return timeout_; }
    void setTimeout(int ms) {
        if (ms > 0) timeout_ = ms;
    }

    void nmt(uint8_t command) {
        Frame f;
        f.size = 2;
        f.data[0] = command;
        f.data[1] = node_;
        bus_.send(f);
    }

    // 通信已异常时也要尽量把“停机”发出去。注意：不保证送达。
    void bestEffortQuickStop() noexcept {
        try {
            Frame f;
            f.id = 0x600u + node_;
            f.size = 8;
            f.data = {0x2b, 0x40, 0x60, 0, 2, 0, 0, 0};
            bus_.send(f);
        } catch (...) {
        }
    }

    template <class T>
    T read(uint16_t index, uint8_t sub = 0) {
        static_assert(std::is_integral<T>::value && sizeof(T) <= 4 && !std::is_same<T, bool>::value,
                      "只支持 1/2/4 字节整数对象");
        Frame q;
        q.id = 0x600u + node_;
        q.size = 8;
        q.data[0] = 0x40;
        encode(q.data.data() + 1, index, 2);
        q.data[3] = sub;
        Frame r = transact(q, index, sub);
        const uint8_t command = r.data[0];
        if ((command & 0xF3u) != 0x43u)
            throw std::runtime_error("对象 " + hex(index, 4) + ":" + hex(sub, 2) +
                                     " 不是加速传输（本程序只支持 SDO 加速读写）");
        unsigned size = 4u - ((command >> 2) & 3u);
        if (size != sizeof(T))
            throw std::runtime_error("对象 " + hex(index, 4) + ":" + hex(sub, 2) + " 数据宽度为 " +
                                     std::to_string(size) + " 字节，与预期 " +
                                     std::to_string(sizeof(T)) + " 字节不符");
        using U = typename std::make_unsigned<T>::type;
        U u = static_cast<U>(decode(r.data.data() + 4, size));
        T result;
        std::memcpy(&result, &u, sizeof(T));
        return result;
    }

    // 不限宽度的读取：按驱动器应答自动识别 1/2/4 字节，用于调试时随手查对象
    struct RawValue {
        uint32_t value;
        unsigned size;
    };

    RawValue readAny(uint16_t index, uint8_t sub = 0) {
        Frame q;
        q.id = 0x600u + node_;
        q.size = 8;
        q.data[0] = 0x40;
        encode(q.data.data() + 1, index, 2);
        q.data[3] = sub;
        Frame r = transact(q, index, sub);
        const uint8_t command = r.data[0];
        if ((command & 0xF3u) != 0x43u)
            throw std::runtime_error("对象 " + hex(index, 4) + ":" + hex(sub, 2) +
                                     " 不是加速传输（本程序只支持加速读写）");
        unsigned size = 4u - ((command >> 2) & 3u);
        return RawValue{decode(r.data.data() + 4, size), size};
    }

    template <class T>
    void write(uint16_t index, uint8_t sub, T value) {
        static_assert(std::is_integral<T>::value && sizeof(T) <= 4 && !std::is_same<T, bool>::value,
                      "只支持 1/2/4 字节整数对象");
        Frame q;
        q.id = 0x600u + node_;
        q.size = 8;
        q.data[0] = static_cast<uint8_t>(0x23u | ((4u - sizeof(T)) << 2));
        encode(q.data.data() + 1, index, 2);
        q.data[3] = sub;
        encode(q.data.data() + 4,
               static_cast<uint32_t>(static_cast<typename std::make_unsigned<T>::type>(value)),
               sizeof(T));
        if (transact(q, index, sub).data[0] != 0x60)
            throw std::runtime_error("SDO 写入应答异常 " + hex(index, 4) + ":" + hex(sub, 2));
    }

    // 与 readAny 配套：按驱动器返回的字节宽度回写，用于类型未知的对象（如 200Ah/200Dh）
    void writeAny(uint16_t index, uint8_t sub, uint32_t value, unsigned size) {
        if (size < 1 || size > 4) throw std::invalid_argument("SDO 写入长度必须是 1..4 字节");
        Frame q;
        q.id = 0x600u + node_;
        q.size = 8;
        q.data[0] = static_cast<uint8_t>(0x23u | ((4u - size) << 2));
        encode(q.data.data() + 1, index, 2);
        q.data[3] = sub;
        encode(q.data.data() + 4, value, size);
        if (transact(q, index, sub).data[0] != 0x60)
            throw std::runtime_error("SDO 写入应答异常 " + hex(index, 4) + ":" + hex(sub, 2));
    }

    // 最近一次收到的 EMCY（心跳/故障报文），供界面展示
    bool hasEmcy() const { return emcyCount_ != 0; }
    uint32_t emcyCount() const { return emcyCount_; }
    uint16_t lastEmcyCode() const { return lastEmcyCode_; }
    uint8_t lastEmcyRegister() const { return lastEmcyRegister_; }
    void clearEmcy() { emcyCount_ = 0; }

private:
    void observe(const Frame& f) {
        if (f.id == static_cast<uint32_t>(0x80u + node_) && f.size >= 2) {
            lastEmcyCode_ = static_cast<uint16_t>(decode(f.data.data(), 2));
            lastEmcyRegister_ = f.size > 2 ? f.data[2] : 0;
            ++emcyCount_;
            return;
        }
        if (f.id == static_cast<uint32_t>(0x700u + node_) && f.size == 1 && f.data[0] == 0) {
            throw LinkError("驱动器已重启（收到 Boot-up 报文），请重新连接");
        }
    }

    void drain() {
        Frame f;
        const int wait = commError_ ? 40 : 0;
        const auto deadline = Clock::now() + std::chrono::milliseconds(wait);
        do {
            while (bus_.receive(f, 0)) observe(f);
            if (wait == 0) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        } while (Clock::now() < deadline);
    }

    Frame transact(const Frame& request, uint16_t index, uint8_t sub) {
        try {
            return transactOnce(request, index, sub);
        } catch (const LinkError&) {
            // 总线偶发错误（另一个程序同时占用 SDO、电机瞬时掉 ACK、错误帧）重试一次，
            // 这类中断通常几十毫秒内自愈
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            return transactOnce(request, index, sub);
        }
    }

    Frame transactOnce(const Frame& request, uint16_t index, uint8_t sub) {
        drain();
        bus_.send(request);
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_);
        Frame f;
        while (Clock::now() < deadline) {
            int ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count());
            if (!bus_.receive(f, ms > 0 ? ms : 1)) continue;
            observe(f);
            if (f.id != static_cast<uint32_t>(0x580u + node_) || f.size != 8) continue;
            if (decode(f.data.data() + 1, 2) != index || f.data[3] != sub) continue;
            if (f.data[0] == 0x80) throw SdoAbort(index, sub, decode(f.data.data() + 4, 4));
            commError_ = false;
            return f;
        }
        commError_ = true;
        throw LinkError("SDO 超时：节点 " + std::to_string(node_) + " 对 " + hex(index, 4) + ":" +
                        hex(sub, 2) + " 无应答（" + std::to_string(timeout_) +
                        " ms）。请检查电机供电、CAN 接线/终端电阻、波特率（默认 1 Mbps）与节点号是否一致");
    }

    static uint32_t decode(const uint8_t* p, unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) v |= static_cast<uint32_t>(p[i]) << (8 * i);
        return v;
    }

    static void encode(uint8_t* p, uint32_t value, unsigned n) {
        for (unsigned i = 0; i < n; ++i) p[i] = static_cast<uint8_t>(value >> (8 * i));
    }

    CanBus& bus_;
    uint8_t node_;
    int timeout_;
    bool commError_ = false;
    uint32_t emcyCount_ = 0;
    uint16_t lastEmcyCode_ = 0;
    uint8_t lastEmcyRegister_ = 0;
};

// 单位换算：手册第 5 章
struct Units {
    double incrementsPerMotorTurn = 0;  // 608F:01 / 608F:02
    double electronicGear = 0;          // 6091:01 / 6091:02
    double mechanicalReduction = 1.0;   // 外置机械减速比（电机圈/输出圈），与 6091 无关

    double unitsPerMotorTurn() const { return incrementsPerMotorTurn / electronicGear; }
    double unitsPerOutputTurn() const { return unitsPerMotorTurn() * mechanicalReduction; }

    int32_t positionFromDegrees(double deg) const {
        return rounded<int32_t>(deg * unitsPerOutputTurn() / 360.0);
    }
    double degreesFromPosition(int32_t uu) const { return double(uu) * 360.0 / unitsPerOutputTurn(); }
    uint32_t velocityFromRpm(double rpm) const { return rounded<uint32_t>(rpm * unitsPerMotorTurn() / 60.0); }
    double rpmFromVelocity(uint32_t uu) const { return double(uu) * 60.0 / unitsPerMotorTurn(); }
    uint32_t accelFromRpmPerSec(double rpmPerSec) const {
        return rounded<uint32_t>(rpmPerSec * unitsPerMotorTurn() / 60.0);
    }

    template <class T>
    static T rounded(double v) {
        if (!std::isfinite(v)) throw std::invalid_argument("数值不是有限数");
        double r = std::round(v);
        if (r < double(std::numeric_limits<T>::lowest()) || r > double(std::numeric_limits<T>::max()))
            throw std::out_of_range("数值超出 CANopen 对象范围");
        return static_cast<T>(r);
    }
};

// 速度限制（rpm）
struct SpeedLimits {
    double hardCap = 0;        // 程序硬限（本机型 3000 rpm）
    double positive = 0;       // 允许的正转最大转速
    double negative = 0;       // 允许的反转最大转速（绝对值）
    double rpmFrom607F = 0;    // 607F 折算出的转速，0 表示未读到
    uint32_t profile607F = 0;
    uint32_t speed6080 = 0;    // 6080 电机最大速度
    uint16_t max2000_0F = 0;   // 2000:0F 最大转速
    uint16_t fwd2006_0A = 0;   // 2006:0A 正向速度阈值
    uint16_t rev2006_0B = 0;   // 2006:0B 反向速度阈值
    uint32_t vmMin6046 = 0;    // 6046:01 VM 速度最小值（rpm，出厂 10）
    uint32_t vmMax6046 = 0;    // 6046:02 VM 速度最大值（rpm，出厂 3000）
};

class Servo {
public:
    static constexpr double kHardMaxRpm = 3000.0;  // PSMP6040D 额定转速 3000 rpm

    // VM 模式控制字特定位（手册 6.4.3 表 6-10）：
    //   bit4 Enable ramp  = 1 → 按 6048h/6049h 加减速（0 = 直接跳变）
    //   bit5 Unlock ramp  = 1 → 输出跟随规划器（0 = 输出锁定为当前速度）
    //   bit6 Reference ramp = 1 → 规划器输入取目标速度（0 = 输入为 0）
    // 三者缺一，6042h 写了也不动，6043h 一直是 0。所以 VM 必须写 0x007F，不能用 0x000F。
    static constexpr uint16_t kCwVmRun = 0x007F;
    static constexpr uint16_t kCwVmHalt = 0x017F;  // 0x007F | bit8(Halt)

    Servo(CanBus& bus, unsigned node, double reduction, int timeout_ms = 300,
          std::function<bool()> cancelled = {})
        : sdo_(bus, node, timeout_ms), cancelled_(std::move(cancelled)) {
        if (!std::isfinite(reduction) || reduction <= 0)
            throw std::invalid_argument("机械减速比必须为正数");
        units_.mechanicalReduction = reduction;
    }

    Servo(const Servo&) = delete;
    Servo& operator=(const Servo&) = delete;
    ~Servo() { shutdownNoThrow(); }

    SdoClient& sdo() { return sdo_; }
    Units& units() { return units_; }
    int mode() const { return mode_; }
    bool configured() const { return configured_; }

    void refreshUnits() {
        uint32_t inc = sdo_.read<uint32_t>(0x608F, 1);
        uint32_t turns = sdo_.read<uint32_t>(0x608F, 2);
        uint32_t gearN = sdo_.read<uint32_t>(0x6091, 1);
        uint32_t gearD = sdo_.read<uint32_t>(0x6091, 2);
        if (!inc || !turns || !gearN || !gearD)
            throw std::runtime_error("编码器分辨率/传动比参数为 0，无法换算单位");
        units_.incrementsPerMotorTurn = double(inc) / double(turns);
        units_.electronicGear = double(gearN) / double(gearD);
        readVelocitySelector();
    }

    uint16_t statusword() {
        feedWatchdog();
        return sdo_.read<uint16_t>(0x6041);
    }

    bool enabledNow() {
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器处于故障状态，请先 err 查看并 clr 复位");
        return (s & 0x006F) == 0x0027;
    }

    bool faultActive() { return (sdo_.read<uint16_t>(0x6041) & 0x0008u) != 0; }
    uint16_t errorCode() { return sdo_.read<uint16_t>(0x603F); }
    int32_t positionRaw() { return sdo_.read<int32_t>(0x6064); }
    int32_t positionEncoder() { return sdo_.read<int32_t>(0x6063); }

    double motorRpm() {
        if (mode_ == 2) {
            // VM 模式的实时转速在 6044h（rpm）；606Ch 在 VM 下可能不刷新
            int16_t vm = 0;
            if (tryRead(0x6044, 0, vm)) return double(vm);
        }
        int32_t raw = sdo_.read<int32_t>(0x606C);
        if (velocitySelector_ == 1)
            return double(raw) * units_.electronicGear * 60.0 / units_.incrementsPerMotorTurn;
        return double(raw);
    }

    // 读取 1003h 报警队列（最多 16 条，FIFO）
    std::vector<Alarm> alarms() {
        std::vector<Alarm> out;
        uint8_t count = 0;
        try {
            count = sdo_.read<uint8_t>(0x1003, 0);
        } catch (const SdoAbort&) {
            return out;
        }
        if (count > 16) count = 16;
        for (uint8_t i = 1; i <= count; ++i) {
            Alarm a;
            try {
                a.raw = sdo_.read<uint32_t>(0x1003, i);
            } catch (const SdoAbort&) {
                break;
            }
            a.code = static_cast<uint16_t>(a.raw & 0xFFFFu);
            a.reaction = static_cast<uint8_t>((a.raw >> 16) & 0xFFu);
            a.autoReset = ((a.raw >> 24) & 0xFFu) != 0;
            out.push_back(a);
        }
        return out;
    }

    SpeedLimits speedLimits() {
        // 1 秒内复用上次读到的限值：连续操作时省掉 5~7 次 SDO 往返，
        // 同时保证上位机在运行中改了 607F/6046h 最多 1 秒后就会生效。
        if (limitsValid_ && limitsMode_ == mode_ &&
            Clock::now() - limitsStamp_ < std::chrono::milliseconds(1000))
            return limits_;
        SpeedLimits lim;
        lim.hardCap = kHardMaxRpm;
        lim.positive = kHardMaxRpm;
        lim.negative = kHardMaxRpm;
        auto apply = [](double& target, double value) {
            if (value > 0 && value < target) target = value;
        };
        try {
            lim.profile607F = sdo_.read<uint32_t>(0x607F);
            if (lim.profile607F > 0 && units_.unitsPerMotorTurn() > 0) {
                lim.rpmFrom607F = double(lim.profile607F) * 60.0 / units_.unitsPerMotorTurn();
                apply(lim.positive, lim.rpmFrom607F);
                apply(lim.negative, lim.rpmFrom607F);
            }
        } catch (const SdoAbort&) {
        }
        uint32_t v = 0;
        if (tryRead(0x6080, 0, v) && v > 0) {
            lim.speed6080 = v;
            apply(lim.positive, double(v));
            apply(lim.negative, double(v));
        }
        if (tryRead(0x2000, 0x0F, lim.max2000_0F) && lim.max2000_0F > 0) {
            apply(lim.positive, double(lim.max2000_0F));
            apply(lim.negative, double(lim.max2000_0F));
        }
        if (tryRead(0x2006, 0x0A, lim.fwd2006_0A) && lim.fwd2006_0A > 0)
            apply(lim.positive, double(lim.fwd2006_0A));
        if (tryRead(0x2006, 0x0B, lim.rev2006_0B) && lim.rev2006_0B > 0)
            apply(lim.negative, double(lim.rev2006_0B));
        if (tryRead(0x6046, 0x02, lim.vmMax6046) && lim.vmMax6046 > 0 && mode_ == 2) {
            // 6046h 只约束 VM 模式；PV 用 607F
            apply(lim.positive, double(lim.vmMax6046));
            apply(lim.negative, double(lim.vmMax6046));
        }
        tryRead(0x6046, 0x01, lim.vmMin6046);
        limits_ = lim;
        limitsValid_ = true;
        limitsMode_ = mode_;
        limitsStamp_ = Clock::now();
        return lim;
    }

    // 改了 607F / 6046h 等限值对象后调用，下一次 speedLimits() 会重新读取
    void invalidateLimits() { limitsValid_ = false; }

    // 轮廓位置模式（PP=1）、速度模式（VM=2）、轮廓速度模式（PV=3）配置；加速度单位 rpm/s
    void configure(int mode, double accRpmPerSec, double decRpmPerSec) {
        if (mode != 1 && mode != 2 && mode != 3)
            throw std::invalid_argument("只实现了 PP(1)、VM(2) 与 PV(3)");
        if (!(accRpmPerSec > 0) || !(decRpmPerSec > 0))
            throw std::invalid_argument("加减速度必须为正数（rpm/s）");
        // 先回到 Pre-operational（SDO 可用），结束时再进 Operational，不广播、不重置驱动器参数
        sdo_.nmt(0x80);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器故障中，请先 clr 复位");
        uint16_t st = s & 0x006F;
        if (st == 0x0027 || st == 0x0007)
            throw std::runtime_error("电机正在使能或快停，切换模式前请先 dis");
        configured_ = false;
        mode_ = 0;
        limitsValid_ = false;
        modeVerified_ = false;
        readWatchdog();
        control(0x0006);
        waitState(0x0021, 2000, "进入准备启动");
        control(0x0007);
        waitState(0x0023, 2000, "进入已启动");
        sdo_.write<uint16_t>(0x2002, 1, 0);  // 控制模式 = CiA402
        sdo_.write<int8_t>(0x6060, 0, static_cast<int8_t>(mode));
        refreshUnits();
        if (mode == 2) {
            // VM：加减速是"转速 / 时间"两段式（6048h/6049h），时间固定写 1 s，
            // 于是 01h 的数值就等于 rpm/s，和 PV 的 6083h/6084h 概念一致，只是单位不同。
            uint32_t accVm = Units::rounded<uint32_t>(accRpmPerSec);
            uint32_t decVm = Units::rounded<uint32_t>(decRpmPerSec);
            if (accVm == 0 || decVm == 0)
                throw std::invalid_argument("VM 模式的加减速度太小，取整后为 0");
            sdo_.write<uint32_t>(0x6048, 0x01, accVm);
            sdo_.write<uint16_t>(0x6048, 0x02, 1);
            sdo_.write<uint32_t>(0x6049, 0x01, decVm);
            sdo_.write<uint16_t>(0x6049, 0x02, 1);
            sdo_.write<int16_t>(0x6042, 0, 0);  // 目标速度先清零
        } else {
            uint32_t acc = units_.accelFromRpmPerSec(accRpmPerSec);
            uint32_t dec = units_.accelFromRpmPerSec(decRpmPerSec);
            // 60C5h/60C6h 是 6083h/6084h 的加速度/减速度上限（出厂都只有 500000 UU/s² ≈ 229 rpm/s）。
            // 从前这里是"超了就抛异常"，实际等于把 acc/dec 锁在 229 rpm/s，用户想收紧斜坡永远失败。
            // 现在改为按需放宽上限：先写上限、再写设定值，保证"说了多少就是多少"。
            uint32_t maxAcc = 0, maxDec = 0;
            if (tryRead(0x60C5, 0, maxAcc) && maxAcc > 0 && acc > maxAcc) {
                try {
                    sdo_.write<uint32_t>(0x60C5, 0, acc);
                } catch (const std::exception&) {
                }
            }
            if (tryRead(0x60C6, 0, maxDec) && maxDec > 0 && dec > maxDec) {
                try {
                    sdo_.write<uint32_t>(0x60C6, 0, dec);
                } catch (const std::exception&) {
                }
            }
            sdo_.write<uint32_t>(0x6083, 0, acc);
            sdo_.write<uint32_t>(0x6084, 0, dec);
        }
        // 暂停停机一律"按 6084 减速 → 停机后保持抱机"，这是高空/垂直轴要的行为
        sdo_.write<int16_t>(0x605D, 0, 1);
        sdo_.write<int16_t>(0x605A, 0, 2);  // 快停：按 6085 减速后自由运行
        if (mode == 1) {
            sdo_.write<int32_t>(0x607A, 0, positionRaw());
            sdo_.write<uint32_t>(0x6082, 0, 0);
        } else if (mode == 3) {
            sdo_.write<int32_t>(0x60FF, 0, 0);  // 使能前先清零目标速度
        }
        sdo_.nmt(1);  // 进入 Operational，便于上位机同时观察 PDO
        mode_ = mode;
        configured_ = true;
        accRpmPerSec_ = accRpmPerSec;
        decRpmPerSec_ = decRpmPerSec;
    }

    void enable() {
        requireConfigured();
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器故障中，请先 clr 复位");
        if ((s & 0x006F) == 0x0027) return;
        if ((s & 0x006F) == 0x0007) throw std::runtime_error("快停状态，请先 dis 再重新配置");
        if (mode_ == 1)
            sdo_.write<int32_t>(0x607A, 0, positionRaw());
        else if (mode_ == 2)
            sdo_.write<int16_t>(0x6042, 0, 0);
        else
            sdo_.write<int32_t>(0x60FF, 0, 0);
        control(0x0006);
        waitState(0x0021, 2000, "进入准备启动");
        control(0x0007);
        waitState(0x0023, 2000, "进入已启动");
        control(0x000F);
        waitState(0x0027, 2000, "使能运行");
        if (mode_ == 2) control(kCwVmRun);  // VM：打开规划器 bit4/5/6，否则目标速度不生效
    }

    // 设定目标转速（rpm，带符号）。PV 写 60FFh，VM 写 6042h，都会校验限值并回读验证。
    void setRpm(double rpm) {
        requireConfigured();
        if (!std::isfinite(rpm)) throw std::invalid_argument("转速不是有限数");
        if (mode_ == 2) {
            setVmRpm(rpm);
            return;
        }
        if (mode_ != 3) throw std::runtime_error("当前不是速度模式（PV/VM），请先 pv 或 vm");
        SpeedLimits lim = speedLimits();
        double cap = rpm >= 0 ? lim.positive : lim.negative;
        if (std::abs(rpm) > cap) {
            throw std::out_of_range("目标转速 " + std::to_string(std::abs(rpm)) + " rpm 超出允许值 " +
                                    std::to_string(cap) + " rpm（受 3000 rpm 硬限与 607F/6080/2000:0F/"
                                    "2006:0A-0B 限制）");
        }
        uint16_t sw = statusword();
        if (sw & 0x0008) throw std::runtime_error("驱动器故障中，请先 err 查看原因，再 clr 复位");
        if ((sw & 0x006F) != 0x0027) throw std::runtime_error("电机未使能，请先 en");
        int32_t raw = Units::rounded<int32_t>(rpm * units_.unitsPerMotorTurn() / 60.0);
        uint32_t profileMax = lim.profile607F;
        if (profileMax > 0 && static_cast<uint32_t>(std::abs(raw)) > profileMax)
            throw std::out_of_range("目标速度换算值 " + std::to_string(std::abs(raw)) +
                                    " 超出 607F 最大轮廓速度 " + std::to_string(profileMax) + " 用户单位/s");
        int32_t back = 0;
        bool ok = false;
        for (int attempt = 0; attempt < 3 && !ok; ++attempt) {
            sdo_.write<int32_t>(0x60FF, 0, raw);
            control(0x000F);  // 清除 halt 位
            back = sdo_.read<int32_t>(0x60FF);
            ok = (back == raw);
            if (!ok) std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        if (!ok) {
            throw std::runtime_error("目标速度未被驱动器接受：写入 " + std::to_string(raw) +
                                     "，回读 " + std::to_string(back) + "（固件可能未锁存，请检查是否已使能）");
        }
        targetRpm_ = rpm;
    }

    // VM 速度模式的目标速度：6042h（int16，单位 rpm），生效值回读 6043h
    void setVmRpm(double rpm) {
        SpeedLimits lim = speedLimits();
        double mag = std::abs(rpm);
        double cap = rpm >= 0 ? lim.positive : lim.negative;
        if (mag > cap) {
            throw std::out_of_range("目标转速 " + std::to_string(mag) + " rpm 超出允许值 " +
                                    std::to_string(cap) +
                                    " rpm（受 3000 rpm 硬限与 6046h/6080/2000:0F 限制）");
        }
        uint16_t sw = statusword();
        if (sw & 0x0008) throw std::runtime_error("驱动器故障中，请先 err 查看原因，再 clr 复位");
        if ((sw & 0x006F) != 0x0027) throw std::runtime_error("电机未使能，请先 en");
        if (mag > 0 && lim.vmMin6046 > 0 && mag < double(lim.vmMin6046)) {
            throw std::out_of_range("VM 模式转速不能低于 6046h:01 的 " + std::to_string(lim.vmMin6046) +
                                    " rpm（出厂 10）；要更低转速请改用 pv");
        }
        int16_t raw = static_cast<int16_t>(std::lround(rpm));
        int16_t back = 0;
        bool ok = false;
        for (int attempt = 0; attempt < 3 && !ok; ++attempt) {
            sdo_.write<int16_t>(0x6042, 0, raw);
            control(kCwVmRun);  // 清 halt 位，并置 bit4/5/6 让规划器跟随目标速度
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            back = sdo_.read<int16_t>(0x6042);  // 6043h 是斜坡瞬时值，只能拿 6042h 判锁存
            ok = (back == raw);
            if (!ok) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        if (!ok) {
            throw std::runtime_error("VM 目标速度未被驱动器接受：写入 " + std::to_string(raw) +
                                     " rpm，6042h 回读 " + std::to_string(back) + " rpm");
        }
        // 6042h 锁存不代表真的转：再确认实际转速确实起来了（可发现抱闸未松、控制字 bit4/5/6 未置位等）
        if (std::abs(rpm) >= 5.0) {
            const auto deadline = Clock::now() + std::chrono::milliseconds(800);
            do {
                checkCancel();
                uint16_t sw = statusword();
                if (sw & 0x0008) throw std::runtime_error("启动过程中驱动器报故障，请 err 查看");
                if ((sw & 0x006F) != 0x0027)
                    throw std::runtime_error("启动过程中驱动器离开使能态（状态字 " + std::to_string(sw) +
                                             "），抱闸已闭合，请 err 查看");
                if (std::abs(motorRpm()) > 1.0) {
                    targetRpm_ = rpm;
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            } while (Clock::now() < deadline);
            throw std::runtime_error("VM 目标速度已写入 " + std::to_string(raw) +
                                     " rpm，但电机 0.8 s 内未转动（检查抱闸是否松开、使能状态、"
                                     "控制字 bit4/5/6 是否为 0x007F）");
        }
        targetRpm_ = rpm;
    }

    // 暂停停机：按 605Dh 选定的方式减速到 0。605Dh=1 时停机完成后驱动器保持抱机状态。
    // timeout_ms <= 0 表示按"当前转速 / 设定减速度"自动算，避免高速时被 3 s 死超时误判。
    void halt(int timeout_ms = 0) {
        if (!configured_) throw std::runtime_error("尚未配置运行模式");
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器故障中，请先 err 查看");
        if (!operationEnabled(s)) throw std::runtime_error("暂停停机要求电机处于使能状态");

        const double rpmNow = std::abs(motorRpm());
        // 每次停车前把 6084h 对齐到设定的 dec：驱动器参数可能被别的上位机改过，
        // 或者根本没落地。只多一次 SDO 往返（约 3 ms），换来"停多久 = 设定的 dec"这个确定性。
        if (mode_ == 3 && decRpmPerSec_ > 0.0) {
            try {
                const uint32_t want = units_.accelFromRpmPerSec(decRpmPerSec_);
                const uint32_t have = sdo_.read<uint32_t>(0x6084);
                if (have != want) sdo_.write<uint32_t>(0x6084, 0, want);
            } catch (const std::exception&) {
                // 写不进去不阻断停车，按驱动器现有斜坡继续
            }
        }
        if (timeout_ms <= 0) {
            const double decUse = decRpmPerSec_ > 0.0 ? decRpmPerSec_ : 3000.0;
            timeout_ms = static_cast<int>(rpmNow / decUse * 1000.0 * 1.8) + 1500;
            if (timeout_ms < 4000) timeout_ms = 4000;
            if (timeout_ms > 20000) timeout_ms = 20000;
        }
        if (mode_ == 1) {
            // PP 用 halt 位停车。先钉死 605Dh=1（普通减速），否则 stopFast 把 605Dh 改成 2
            // 之后，PP 的普通停机也会被带到 6085h 的快停斜坡上。
            try {
                sdo_.write<int16_t>(0x605D, 0, 1);
            } catch (const std::exception&) {
            }
            // stopFast 还会把 6084h 临时改成快停值，PP 的 halt 走的就是 6084h，这里一并恢复。
            if (decRpmPerSec_ > 0.0) {
                try {
                    sdo_.write<uint32_t>(0x6084, 0, units_.accelFromRpmPerSec(decRpmPerSec_));
                } catch (const std::exception&) {
                }
            }
            control(0x010F);
        } else if (mode_ == 2) {
            // VM 同样"给 0 就走斜坡"，这样减速快慢由 6049h 掌握，而不是固件内部的固定斜率
            sdo_.write<int16_t>(0x6042, 0, 0);
            control(kCwVmRun);
        } else {
            // PV：直接把目标速度写 0，驱动器按 6084h 减速。比 halt 位（固件内部慢减速）快得多，
            // 也与钛虎那台"给 0 就停"的模型一致。
            sdo_.write<int32_t>(0x60FF, 0, 0);
        }
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        for (;;) {
            checkCancel();
            uint16_t sw = statusword();
            if (sw & 0x0008) throw std::runtime_error("停机过程中出现故障（多半是减速过猛导致母线过压/过流），请 err 查看");
            if (std::abs(motorRpm()) <= 2.0) {
                targetRpm_ = 0;
                return;
            }
            if (Clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(3));
        }
        throw std::runtime_error(
            "停机超时：" + std::to_string(timeout_ms) + " ms 内未降到 2 rpm（起始 " +
            std::to_string(static_cast<int>(rpmNow)) + " rpm，设定 dec " +
            std::to_string(static_cast<int>(decRpmPerSec_)) +
            " rpm/s）。请核对 6084h 是否被改小、负载是否过重，或把 dec 调大");
    }

    // 快速停车（PV 专用，依据手册表 4-7 / 4.1.4 / 6085h 定义）：
    // 605Dh=2 让 halt 位（6040h bit8）走 6085h 斜坡，停完保持抱机；确认零速（6041h bit12）
    // 后再 60FFh=0、6040h=0x0007 失能，让自动抱闸闭合。全程不靠"写 0 走 6084"。
    struct FastStopReport {
        double decUsed = 0;       // 本次设定的快停减速度（rpm/s）
        double decMeasured = 0;   // 实测平均减速度（rpm/s，取 100 rpm 以上那段，避开固件零速收敛）
        int rampMs = 0;           // halt 到零速
        int midMs = 0;            // 降到 150 rpm 的时刻（斜坡主体）
        int tailMs = 0;           // 150 rpm → 确认零速（固件零速收敛，与设定无关）
        double rpmStartMeas = 0;  // 实测起始转速
        int brakeMs = 0;          // 失能指令 → 电机断电（= 2002h:0Ah 延时，抱闸在这之前已机械闭合）
        bool zeroReached = false; // 606Ch 连续 3 次 ≤2 rpm（不再等 bit12，该位本固件滞后约 400 ms）
        bool bit12Zero = false;   // 确认零速那一刻的 6041h bit12，仅诊断用
        bool sagDetected = false; // 下坠看门狗：出现与运动方向相反的速度 = 负载把轴拖走
        double sagRpm = 0;        // 下坠时的反向转速（绝对值）
        int brakeFunc = -1;       // 2004h:05h，30 = 自动抱闸启用；-1 = 读不到
        int brakeDelayMs = -1;    // 2002h:0Ah 抱闸输出关闭至电机不通电延时
        int haltMode = -1;        // 605Dh 回读值，2 = halt 走 6085h
        uint32_t dec6084 = 0;     // 6084h 实际值（双保险：halt 若仍走 6084 也是快停斜率）
        uint32_t dec6085 = 0;     // 6085h 实际值
        uint32_t maxDec6086 = 0;  // 60C6h 实际值（6084h 的减速度上限，决定设定值会不会被削）
        long long posDeltaUu = 0; // 失能后 250 ms 的位置漂移（电机轴 UU）
        bool posObserved = false;
        int rampType = -1;        // 6086h：0 梯形 / 3 S 曲线
        bool usedHalt = false;    // true = 走 6040h bit8（halt 位），false = 走 60FFh=0
        double zeroRpmUsed = 0;   // 本次判定"已停稳"用的转速阈值
    };

    // useHalt：true 走 6040h bit8（手册表 4-7 路径）；false 走 60FFh=0。实测两者耗时相同。
    // zeroRpm：判定"已停稳"的转速阈值。这台固件在 150 rpm 以下的收尾要 400 ms 左右，
    //          而低于 20~30 rpm 时人耳已听不出转动，等它慢慢爬到 0 就是用户感觉的"停顿一拍"。
    //          提高该阈值可让失能时刻贴近"听起来停住"，代价是抱闸要接住这点残余转速。
    FastStopReport stopFast(double decRpmPerSec, int timeoutMs = 0, bool useHalt = true,
                            double zeroRpm = 20.0) {
        if (!configured_) throw std::runtime_error("尚未配置运行模式");
        if (mode_ != 3) throw std::runtime_error("快速停车只在 PV（6060h=3）下实现，请先 pv");
        if (!(decRpmPerSec > 0)) throw std::invalid_argument("快停减速度必须为正数");
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器故障中，请先 err 查看");
        if (!operationEnabled(s)) throw std::runtime_error("电机未使能，无需快停");

        FastStopReport rep;
        rep.decUsed = decRpmPerSec;

        // 3. 6085h：独立于 6084h 的快停减速度，单位同样是"用户单位/s²"，换算方式一致
        const uint32_t decUu = units_.accelFromRpmPerSec(decRpmPerSec);
        // 60C6h 是 6084h 的减速度上限（手册：6084h 大小受 60C6h 限制），出厂仅 500000 UU/s²。
        // halt 位在这台固件上实测仍按 6084h 减速，所以先把上限放宽，再把 6084h 也对齐到快停值，
        // 这样无论固件最终走 6085h 还是 6084h，拿到的都是同一个快停斜率。
        try {
            const uint32_t c6 = sdo_.read<uint32_t>(0x60C6);
            rep.maxDec6086 = c6;
            if (c6 < decUu) {
                sdo_.write<uint32_t>(0x60C6, 0, decUu);
                rep.maxDec6086 = sdo_.read<uint32_t>(0x60C6);
            }
        } catch (const std::exception&) {
        }
        sdo_.write<uint32_t>(0x6084, 0, decUu);
        sdo_.write<uint32_t>(0x6085, 0, decUu);
        const uint32_t decBack = sdo_.read<uint32_t>(0x6085);
        if (decBack != decUu)
            throw std::runtime_error("6085h 写入后回读不一致（写 " + std::to_string(decUu) + "，读 " +
                                     std::to_string(decBack) + "），驱动器可能拒绝该值");
        rep.dec6085 = decBack;
        try {
            rep.dec6084 = sdo_.read<uint32_t>(0x6084);
        } catch (const std::exception&) {
        }
        try {
            rep.rampType = static_cast<int>(sdo_.read<int16_t>(0x6086));
        } catch (const std::exception&) {
        }

        // 8. 自动抱闸必须启用，否则失能后抱闸不会闭合
        try {
            rep.brakeFunc = static_cast<int>(sdo_.read<uint16_t>(0x2004, 0x05));
            if (rep.brakeFunc != 30) {
                sdo_.write<uint16_t>(0x2004, 0x05, 30);
                rep.brakeFunc = static_cast<int>(sdo_.read<uint16_t>(0x2004, 0x05));
            }
        } catch (const std::exception&) {
            rep.brakeFunc = -1;
        }
        // 9. 抱闸断电延时：决定"抱闸咬住后再撤转矩"留多久
        try {
            rep.brakeDelayMs = static_cast<int>(sdo_.read<uint16_t>(0x2002, 0x0A));
        } catch (const std::exception&) {
            rep.brakeDelayMs = -1;
        }

        // 2. 605Dh=2：halt 位走 6085h 斜坡，停完保持抱机（不是抱闸）
        sdo_.write<int16_t>(0x605D, 0, 2);
        try {
            rep.haltMode = static_cast<int>(sdo_.read<int16_t>(0x605D));
        } catch (const std::exception&) {
            rep.haltMode = -1;
        }

        if (timeoutMs <= 0) {
            const double rpmNow = std::abs(motorRpm());
            timeoutMs = static_cast<int>(rpmNow / decRpmPerSec * 1000.0 * 2.0) + 1500;
            if (timeoutMs < 3000) timeoutMs = 3000;
            if (timeoutMs > 15000) timeoutMs = 15000;
        }

        double rpmStart = 99.0;
        double rpmStartSigned = 0.0;
        try {
            rpmStartSigned = motorRpm();
            rpmStart = std::abs(rpmStartSigned);
        } catch (const std::exception&) {
        }

        // 4. 触发减速。两条路，实测差别很大：
        //    ① 6040h=0x010F（halt 位）——手册表 4-7 的快停路径，但本固件在低速段收尾极慢，
        //       实测 2000 rpm 停车 150→0 要 392 ms，整段 886 ms；
        //    ② 60FFh=0——和普通 stop 同一条路，走 6084h（已被写成快停值），低速段收尾短得多。
        //    默认用 ②，把 halt 位留给 detail 对比（useHalt=true）。
        rep.usedHalt = useHalt;
        const auto tRamp = Clock::now();
        if (useHalt)
            control(0x010F);
        else
            sdo_.write<int32_t>(0x60FF, 0, 0);
        // 实测斜率：只取 100 rpm 以上那一段。末尾几十一百毫秒是固件零速收敛（606Fh/6070h
        // 判定 + 最小减速段），把它算进去会让"实测减速度"永远偏低，看不出 6085h 到底生效没。
        double rpmHigh = rpmStart;
        auto tHigh = Clock::now();
        // 150 rpm 分界：这一段以下基本是固件零速收敛（606Fh/6070h 判定 + 内部最小减速段），
        // 与 6084h/6085h 设定无关。把它单独量出来，"还想更快"才知道该动哪里、哪里动不了。
        bool midHit = false;
        auto tMid = Clock::now();
        bool zero = false;
        int stableCount = 0;   // 606Ch 连续满足 ≤ 阈值 的采样次数
        int sagCount = 0;      // 反向速度连续出现次数（防单次噪声误报）
        const double dirSign = rpmStartSigned >= 0 ? 1.0 : -1.0;
        rep.zeroRpmUsed = zeroRpm;
        const auto deadline = tRamp + std::chrono::milliseconds(timeoutMs);
        for (;;) {
            checkCancel();
            uint16_t sw = statusword();
            if (sw & 0x0008)
                throw std::runtime_error("快停过程中报故障（多为减速度过大导致母线过压/过流），请 err 查看");
            if (!operationEnabled(sw))
                throw std::runtime_error("快停过程中驱动器意外离开使能态，抱闸可能已闭合、未按流程失能");
            const bool zeroBit = (sw & 0x1000) != 0;
            double vSigned = 0.0;
            double v = 99.0;
            try {
                vSigned = motorRpm();
                v = std::abs(vSigned);
            } catch (const std::exception&) {
            }
            if (v > 100.0) {
                rpmHigh = v;
                tHigh = Clock::now();
            }
            if (!midHit && rpmStart > 300.0 && v <= 150.0) {
                midHit = true;
                tMid = Clock::now();
            }
            // 下坠看门狗：减速时出现与起始方向相反的速度，说明负载已把轴拖走（伺服托不住）。
            // 持续 5 次采样（约 10 ms）才认定，避免零速附近的符号抖动误报。
            if (rpmStart > 20.0 && vSigned * dirSign < -10.0) {
                if (++sagCount >= 5) {
                    rep.sagDetected = true;
                    rep.sagRpm = std::abs(vSigned);
                    break;
                }
            } else {
                sagCount = 0;
            }
            // 5. 停稳判定：606Ch 连续 3 次 ≤ zeroRpm 即确认停稳。
            //    原判据还要求 6041h bit12，实测该位在本固件上滞后，造成"停住后还要等"。
            //    606Ch 是实时转速，连续 3 次达标已足够保证不带速夹闸，且能显著缩短依赖伺服的暴露时间。
            if (v <= zeroRpm) {
                if (++stableCount >= 3) {
                    zero = true;
                    rep.bit12Zero = zeroBit;
                    break;
                }
            } else {
                stableCount = 0;
            }
            if (Clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        rep.rampMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - tRamp).count());
        rep.zeroReached = zero;
        rep.rpmStartMeas = rpmStart;
        if (midHit) {
            rep.midMs = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(tMid - tRamp).count());
            rep.tailMs = rep.rampMs - rep.midMs;
        }
        if (rpmStart > 150.0) {
            const double tHighS = std::chrono::duration<double>(tHigh - tRamp).count();
            if (tHighS > 0.05) rep.decMeasured = (rpmStart - rpmHigh) / tHighS;
        }
        // 10. 负载正在下坠：伺服已经托不住，抱闸是唯一出路 → 立即失能，不再等零速
        if (rep.sagDetected) {
            try {
                sdo_.write<int32_t>(0x60FF, 0, 0);
            } catch (const std::exception&) {
            }
            try {
                control(0x0007);
            } catch (const std::exception&) {
            }
            targetRpm_ = 0;
            throw std::runtime_error(
                "！检测到负载下坠：反向 " + std::to_string(static_cast<int>(rep.sagRpm)) +
                " rpm，伺服已托不住，已立即失能让抱闸接管。请检查负载重量、重力预设 200Ah:1Fh、抱闸是否打滑");
        }
        // 11. 没停稳绝不失能：宁可保持抱机报错，也不让抱闸在转动中夹紧
        if (!zero)
            throw std::runtime_error(
                "快停超时：" + std::to_string(timeoutMs) + " ms 内未确认零速（606Ch 连续 3 次 ≤2 rpm）。"
                "已保持抱机、未失能。请把 6085h 调小或检查负载");

        // 6. 停稳后目标速度清零，避免下次使能瞬间又冲出去
        sdo_.write<int32_t>(0x60FF, 0, 0);

        // 交接观察：先记失能前的位置。失能瞬间伺服力矩撤销、由抱闸接管，
        // 垂直负载会"顿"一下，本质就是这几十毫秒里轴往回走了多少。
        int32_t posBefore = 0;
        bool havePos = false;
        try {
            posBefore = sdo_.read<int32_t>(0x6064);
            havePos = true;
        } catch (const std::exception&) {
        }

        // 7. 6040h = 0x0007 失能 → 自动抱闸闭合（顺序由 2002h:0Ah 延时保证）
        const auto tBrake = Clock::now();
        control(0x0007);
        const auto brakeDeadline = tBrake + std::chrono::milliseconds(600);
        while (Clock::now() < brakeDeadline) {
            if (!operationEnabled(statusword())) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        rep.brakeMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - tBrake).count());
        // 再观察 250 ms 的位置漂移：负值（对应正转方向的反向）持续变大 = 抱闸没咬住，
        // 负值很小且稳定 = 抱闸咬住了，你听到/感觉到的"顿"就是这一次交接的机械位移。
        if (havePos) {
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            try {
                rep.posDeltaUu = static_cast<long long>(sdo_.read<int32_t>(0x6064)) - posBefore;
                rep.posObserved = true;
            } catch (const std::exception&) {
            }
        }
        targetRpm_ = 0;
        return rep;
    }

    // 快速失能：发出 shutdown 后最多等 250 ms 就返回。
    // 抱闸在"离开 Operation enabled"的瞬间就开始闭合，而驱动器内部的
    // 抱闸断电延时（2002h:0Ah，本机 400 ms）会在后台继续执行完，
    // 所以这里不必阻塞等它把功率级断干净——否则每次 stop 都要多等半秒。
    void disableFast(int settle_ms = 120) {
        uint16_t s = statusword();
        if (s & 0x0008) {
            control(0x0007);
            configured_ = false;
            mode_ = 0;
            return;
        }
        if (!operationEnabled(s)) return;
        control(0x0007);  // Disable operation：本固件用这条才真正离开使能态 → 抱闸闭合
        const auto deadline = Clock::now() + std::chrono::milliseconds(settle_ms);
        while (Clock::now() < deadline) {
            if (!operationEnabled(statusword())) return;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }

    void disable() {
        uint16_t s = statusword();
        if (s & 0x0008) {
            control(0x0007);  // 故障状态下尽力切到已启动
            configured_ = false;
            mode_ = 0;
            return;
        }
        if ((s & 0x006F) == 0x0027) {
            halt();
        }
        s = statusword();
        if ((s & 0x004F) == 0x0040) {
            control(0x0006);
            waitState(0x0021, 2000, "进入准备启动");
        }
        control(0x0007);
        waitState(0x0023, 2000, "进入已启动（失能）");
    }

    // 故障复位：使能→失能后，控制字 bit7 上升沿
    void resetFault() {
        uint16_t sw = statusword();
        bool faultBit = (sw & 0x0008) != 0;
        uint16_t code = 0;
        try {
            code = sdo_.read<uint16_t>(0x603F);
        } catch (const SdoAbort&) {
        }
        if (!faultBit && code == 0) {
            configured_ = false;
            mode_ = 0;
            return;
        }
        if ((sw & 0x006F) == 0x0027) {
            try {
                halt();
            } catch (const std::exception&) {
            }
            try {
                control(0x0007);
            } catch (const std::exception&) {
            }
        }
        control(0x0000);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        control(0x0080);  // bit7 上升沿
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        control(0x0000);
        const auto deadline = Clock::now() + std::chrono::milliseconds(3000);
        while (Clock::now() < deadline) {
            checkCancel();
            if (!(statusword() & 0x0008)) {
                configured_ = false;
                mode_ = 0;
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        throw std::runtime_error("故障复位失败：状态字故障位仍为 1，请先排除故障原因（err 查看）");
    }

    // ---- 轮廓位置模式 ----
    void moveAbsolute(int32_t target, uint32_t speedUU, int timeout_ms) {
        requireEnabledPP();
        validatePosition(target);
        if (speedUU == 0) throw std::invalid_argument("轮廓速度不能为 0");
        uint32_t maxSpeed = sdo_.read<uint32_t>(0x607F);
        if (maxSpeed > 0 && speedUU > maxSpeed) throw std::out_of_range("轮廓速度超过 607F 限值");
        control(0x002F);  // bit4=0, bit5=1 立即更新, bit6=0 绝对
        waitFor([](uint16_t s) { return !(s & 0x1000); }, 2000, "等待新指令位清零");
        sdo_.write<uint32_t>(0x6081, 0, speedUU);
        sdo_.write<int32_t>(0x607A, 0, target);
        control(0x003F);  // bit4 上升沿，启动
        waitFor([](uint16_t s) { return (s & 0x1000) != 0; }, 2000, "等待新指令位上升");
        control(0x002F);
        waitFor([](uint16_t s) { return !(s & 0x1000); }, 2000, "等待新指令位清零2");
        uint32_t window = sdo_.read<uint32_t>(0x6067);
        waitFor(
            [&](uint16_t s) {
                if (s & 0x2000) throw std::runtime_error("位置模式跟随误差过大");
                int64_t delta = int64_t(sdo_.read<int32_t>(0x6064)) - int64_t(target);
                return (s & 0x0400) && std::llabs(delta) <= int64_t(window);
            },
            timeout_ms, "等待到达目标位置");
    }

    void moveRelative(double degrees, uint32_t speedUU, int timeout_ms) {
        requireEnabledPP();
        int64_t target = int64_t(positionRaw()) + int64_t(units_.positionFromDegrees(degrees));
        if (target < std::numeric_limits<int32_t>::min() || target > std::numeric_limits<int32_t>::max())
            throw std::out_of_range("相对目标位置溢出");
        moveAbsolute(static_cast<int32_t>(target), speedUU, timeout_ms);
    }

    void pollHealth() {
        checkCancel();
        if (configured_) {
            feedWatchdog();
        }
    }

    void shutdownNoThrow() noexcept {
        if (!touched_) return;
        stopping_ = true;
        try {
            if (configured_ && operationEnabled(statusword())) halt();
        } catch (...) {
        }
        try {
            disableFast();
        } catch (...) {
            sdo_.bestEffortQuickStop();
        }
        touched_ = false;
    }

    double targetRpm() const { return targetRpm_; }
    double accRpmPerSec() const { return accRpmPerSec_; }
    double decRpmPerSec() const { return decRpmPerSec_; }
    int velocitySelector() const { return velocitySelector_; }

private:
    void readVelocitySelector() {
        uint16_t sel = 0;
        if (tryRead(0x2006, 0x12, sel)) velocitySelector_ = sel;
        else velocitySelector_ = 0;  // 旧固件无此对象，606C 默认即 rpm
    }

    template <class T>
    bool tryRead(uint16_t index, uint8_t sub, T& out) {
        try {
            out = sdo_.read<T>(index, sub);
            return true;
        } catch (const SdoAbort&) {
            return false;
        }
    }

    void feedWatchdog() {
        if (!watchdogMs_ || Clock::now() < nextFeed_) return;
        sdo_.write<uint16_t>(0x200C, 0x1B, watchdogMs_);
        nextFeed_ = Clock::now() + std::chrono::milliseconds(watchdogMs_ / 3);
    }

    void readWatchdog() {
        watchdogMs_ = 0;
        uint16_t ms = 0;
        if (tryRead(0x200C, 0x1B, ms)) {
            if (ms && ms < 1000)
                throw std::runtime_error("通信看门狗时间小于 1000 ms，本测试程序无法可靠喂狗，请先用上位机改大或关闭");
            watchdogMs_ = ms;
        }
        nextFeed_ = Clock::time_point{};
        if (watchdogMs_) feedWatchdog();
    }

    void checkCancel() {
        if (!stopping_ && cancelled_ && cancelled_()) throw std::runtime_error("已被用户中断");
    }

    void control(uint16_t value) {
        touched_ = true;
        sdo_.write<uint16_t>(0x6040, 0, value);
    }

    void waitState(uint16_t expected, int timeout_ms, const char* what) {
        waitFor([expected](uint16_t s) { return (s & 0x006F) == expected; }, timeout_ms, what);
    }

    template <class Pred>
    void waitFor(Pred pred, int timeout_ms, const std::string& what) {
        const auto deadline = Clock::now() + std::chrono::milliseconds(timeout_ms);
        for (;;) {
            checkCancel();
            uint16_t s = statusword();
            if (s & 0x0008) throw std::runtime_error("等待“" + what + "”时驱动器报故障，请 err 查看");
            if (pred(s)) return;
            if (Clock::now() >= deadline) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
        throw std::runtime_error("超时：等待“" + what + "”");
    }

    void requireConfigured() {
        checkCancel();
        if (!configured_ || mode_ == 0) throw std::runtime_error("尚未配置运行模式，请先 pv 或 pp");
        // 6061h 每 2 秒核对一次即可：驱动器若中途掉电重启，最多 2 秒后会被发现，
        // 而正常连续操作时省掉这次读取，减少一次 SDO 往返。
        if (modeVerified_ && Clock::now() - lastVerify_ < std::chrono::milliseconds(2000)) return;
        int8_t actual = sdo_.read<int8_t>(0x6061);
        if (actual != mode_) throw std::runtime_error("驱动器当前模式 " + std::to_string(int(actual)) +
                                                      " 与本程序配置不一致，请重新 pv/pp");
        modeVerified_ = true;
        lastVerify_ = Clock::now();
    }

    void requireEnabledPP() {
        requireConfigured();
        if (mode_ != 1) throw std::runtime_error("当前不是轮廓位置模式，请先 pp");
        uint16_t s = statusword();
        if (s & 0x0008) throw std::runtime_error("驱动器故障中，请先 clr");
        if ((s & 0x006F) != 0x0027) throw std::runtime_error("电机未使能，请先 en");
    }

    void validatePosition(int32_t target) {
        int32_t lo = sdo_.read<int32_t>(0x607D, 1);
        int32_t hi = sdo_.read<int32_t>(0x607D, 2);
        if (lo > hi) throw std::runtime_error("607D 软件限位上下限异常");
        if (target < lo || target > hi)
            throw std::out_of_range("目标位置 " + std::to_string(target) + " 超出软件限位 " +
                                    std::to_string(lo) + ".." + std::to_string(hi) + " 用户单位");
    }

    SdoClient sdo_;
    Units units_;
    int mode_ = 0;
    bool configured_ = false;
    bool touched_ = false;
    bool stopping_ = false;
    int velocitySelector_ = 0;
    uint16_t watchdogMs_ = 0;
    Clock::time_point nextFeed_{};
    double targetRpm_ = 0;
    double accRpmPerSec_ = 0;
    double decRpmPerSec_ = 0;
    // 限值与模式校验的缓存：每敲一次 f/r 不必把 607F/6080/6046/6061 全部重读一遍，
    // 这能把"按键到动作"的延迟从上百毫秒压到十几毫秒。
    SpeedLimits limits_;
    bool limitsValid_ = false;
    int limitsMode_ = -1;
    Clock::time_point limitsStamp_{};
    bool modeVerified_ = false;
    Clock::time_point lastVerify_{};
    std::function<bool()> cancelled_;
};

}  // namespace psmp
