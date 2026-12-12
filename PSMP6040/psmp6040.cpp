// PSMP6040D-CANopen 测试程序（Linux SocketCAN / CANopen CiA402）
// 编译：g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic psmp6040.cpp -o psmp6040 -pthread
#include "cia402.hpp"

#include <cerrno>
#include <csignal>
#include <cstdio>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

volatile std::sig_atomic_t gInterrupted = 0;
bool gDetail = false;  // detail 命令：打印 sf 的完整诊断（默认只给一行结论）

void onSignal(int) {
    gInterrupted = 1;
}

const char* modeName(int mode) {
    switch (mode) {
        case 1: return "轮廓位置模式 PP";
        case 2: return "速度模式 VM";
        case 3: return "轮廓速度模式 PV";
        case 6: return "原点回归模式 HM";
        case 7: return "插补模式 IP";
        case 8: return "循环同步位置 CSP";
        case 9: return "循环同步速度 CSV";
        case 10: return "循环同步转矩 CST";
        default: return "其它/未定义";
    }
}

const char* reactionName(uint8_t code) {
    switch (code) {
        case 0: return "自由停机并进入故障状态";
        case 1: return "按慢速曲线停机并进入故障状态";
        case 2: return "按快速曲线停机并进入故障状态";
        case 3: return "暂停锁轴，不进入故障状态";
        case 4: return "仅警告，不改变运行状态";
        case 5: return "忽略并记录到 1003h";
        case 6: return "忽略且不记录";
        default: return "未知";
    }
}

template <class T>
bool rd(psmp::SdoClient& s, uint16_t index, uint8_t sub, T& out) {
    try {
        out = s.read<T>(index, sub);
        return true;
    } catch (const psmp::SdoAbort&) {
        return false;
    }
}

std::string fixed(double value, int digits = 2) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(digits) << value;
    return out.str();
}

void help() {
    std::cout << R"(
命令（一行一条，回车执行）：
  读取
    st / status          读取完整状态：状态字、模式、错误码、位置、转速、电压、温度、电流、转矩、限位
    p                    读取当前位置（用户单位 UU 与输出轴角度）
    s                    读取当前转速（606Ch 与 200Bh:02）
    err / e              读取当前错误码 603Fh、报警队列 1003h，并给出中文原因与排查建议
    lim                  读取速度相关限值（607Fh / 6080h / 2000h:0Fh / 2006h:0Ah-0Bh）
    unit                 读取并显示单位换算参数（608Fh / 6091h / 机械减速比）
    node                 显示当前节点号

  使能与停机（高空/垂直轴安全逻辑：走就松闸，停就抱闸，不需要手动 en/dis）
    pv [acc dec]         配置轮廓速度模式 PV；acc/dec 单位 rpm/s（默认 10000 3000）
    vm [acc dec]         配置速度模式 VM（6042h 目标速度，6048h/6049h 加减速）
    pp [acc dec]         配置轮廓位置模式 PP
    f <rpm>              正转，例如 f 300      （1..3000）  自动使能 → 抱闸松开 → 起步
    r <rpm>              反转，例如 r 300      （1..3000）  同上
    v <±rpm>             带符号设定目标转速，例如 v -1200
    stop                 安全停车：按 dec 减速到 0 → 失能 → 抱闸闭合
    sf / stopfast        快速停车：605Dh=2 + halt 位，6085h/6084h 双斜坡 → 降到 sfrpm 即失能抱闸
    sfrpm <rpm>          sf 的"停稳"阈值（默认 20 rpm）：降到该值就抱闸，不等爬到 0
    fastdec <rpm/s>      写 6085h 快停减速度（默认 6000，独立于 dec，需失能）
    curve <0|3>          斜坡曲线：0 梯形（最快）/ 3 S 曲线（最柔，出厂 3）；需失能
    hold                 保持使能停（抱闸不合，仅调试用；垂直轴别用）
    en / dis             手动使能 / 失能（正常流程用不到，排障时才用）

  速度参数
    acc <rpm/s>          加速度（默认 10000，可到 30000）；失能且已配 PV/VM 时立即写入 6083h
    dec <rpm/s>          减速度（默认 3000，可到 30000）；失能且已配 PV/VM 时立即写入 6084h
    smax <rpm>           设置 607Fh 最大轮廓速度（<=3000 rpm，仅 RAM，需失能）

  位置控制（可选，到位后自动失能抱闸）
    abs <deg> <rpm> [s]  输出轴绝对位置，例：abs 90 60 30
    rel <deg> <rpm> [s]  相对当前位置移动，例：rel -10 20 10

  故障与调优
    clr / reset          清除报警（6040h bit7 上升沿），随后重配 PV 但保持失能（抱闸闭合）
    tune                 一键写入全部调优参数并 save（需失能）
    brake                读抱闸 PWM 占空比 2002h:04h 与断电延时 2002h:0Ah
    brake <1-100>        写占空比（出厂 50，手册建议 ≥90）
    brake delay <ms>     写"抱闸输出关闭至电机不通电"延时（出厂 1，垂直轴 300~400）
    grav                 查看重力预设 200Ah:1Fh / 20h 与辨识状态 200Dh:0Bh
    grav on              在线辨识负载重力并启用（需已使能、零速；松闸前先托住负载）
    grav off             关闭重力预设（预设值保留）
    grav set <转矩>       手动写预设转矩（0.1% 额定，例如 grav set 300），并启用

  其它
    mon <ms>             监控 ms 毫秒：实时打印目标/实际转速、位置、状态字
    rd <idx> [sub]       读任意对象，十六进制，例：rd 2002 04 或 rd 2002h 04h
    dbg                  切换原始 CAN 报文显示
    detail               切换 sf 的详细诊断输出（默认只给一行结论）
    id <n>               修改节点号并保存（需失能，改完需重新上电、重新运行本程序）
    save                 把当前参数写入驱动器 Flash（需失能；不保存则断电丢失）
    h / help             显示本帮助
    q / quit             停机、失能并退出

说明：f / r / v / abs / rel 会在需要时自动配置模式、自动使能（松闸），无需手动 en；
      所有停车路径（stop、到位、出错、Ctrl-C、q 退出）都会先减速再失能，让抱闸闭合。
      程序启动时不会发送任何运动指令。
)";
}

void printStatus(psmp::Servo& m) {
    auto& s = m.sdo();
    uint16_t sw = m.statusword();
    std::cout << "\n== 驱动器状态 ==\n";
    std::cout << "状态字 6041h : " << psmp::hex(sw, 4) << "  " << psmp::stateName(sw) << '\n';
    std::cout << "位标志       : "
              << ((sw & 0x0008) ? "故障 " : "")
              << ((sw & 0x0080) ? "警告 " : "")
              << ((sw & 0x0200) ? "远程 " : "")
              << ((sw & 0x0400) ? "目标到达 " : "")
              << ((sw & 0x0800) ? "内部限幅 " : "")
              << ((sw & 0x0010) ? "功率级带电" : "功率级未投入（未使能）") << '\n';
    std::cout << "抱闸         : " << (psmp::brakeReleased(sw) ? "松开（使能中，轴由伺服锁定）"
                                                             : "闭合（未使能，轴由抱闸锁定）")
              << '\n';

    int8_t mode = 0;
    if (rd(s, 0x6061, 0, mode))
        std::cout << "当前模式     : " << int(mode) << "（" << modeName(mode) << "）\n";

    uint16_t err = 0;
    if (rd(s, 0x603F, 0, err)) {
        std::cout << "错误码 603Fh : " << psmp::hex(err, 4) << "  " << psmp::faultText(err) << '\n';
        if (const char* hint = psmp::faultHint(err)) std::cout << "排查建议     : " << hint << '\n';
    }

    int32_t pos = 0;
    if (rd(s, 0x6064, 0, pos)) {
        std::cout << "位置 6064h   : " << pos << " UU";
        if (m.units().unitsPerOutputTurn() > 0)
            std::cout << "（输出轴 " << fixed(m.units().degreesFromPosition(pos), 2) << " deg）";
        std::cout << '\n';
    }

    int32_t vel = 0;
    if (rd(s, 0x606C, 0, vel)) {
        std::cout << "转速 606Ch   : " << vel
                  << (m.velocitySelector() == 1 ? " 用户单位/s" : " rpm") << '\n';
    }
    // 转速分两行：电机轴（编码器侧，所有限值都按它算）与输出轴（除以机械减速比）
    {
        double motorRpm = 0;
        bool ok = false;
        try {
            motorRpm = m.motorRpm();
            ok = true;
        } catch (...) {
        }
        if (ok) {
            const double reduction = m.units().mechanicalReduction;
            const double outRpm = reduction > 0 ? motorRpm / reduction : motorRpm;
            std::cout << "电机轴转速   : " << fixed(motorRpm, 2) << " rpm\n";
            std::cout << "输出轴转速   : " << fixed(outRpm, 2) << " rpm"
                      << "（机械减速比 " << fixed(reduction, 3) << "）\n";
        }
    }
    int16_t rpm200b = 0;
    if (rd(s, 0x200B, 0x02, rpm200b)) std::cout << "转速 200Bh:02: " << rpm200b << " rpm\n";

    int32_t target = 0;
    if (rd(s, 0x60FF, 0, target)) std::cout << "目标速度 60FFh: " << target << " 用户单位/s\n";
    if (mode == 2) {
        int16_t vmTarget = 0, vmActual = 0;
        if (rd(s, 0x6042, 0, vmTarget)) std::cout << "目标速度 6042h: " << vmTarget << " rpm（VM）\n";
        if (rd(s, 0x6044, 0, vmActual)) std::cout << "实际速度 6044h: " << vmActual << " rpm（VM）\n";
    }

    uint16_t volt = 0;
    if (rd(s, 0x200B, 0x15, volt)) std::cout << "母线电压     : " << fixed(volt * 0.1, 1) << " V\n";
    int16_t temp = 0;
    if (rd(s, 0x200B, 0x16, temp)) std::cout << "模块温度     : " << temp << " ℃\n";
    int16_t torque = 0;
    if (rd(s, 0x6077, 0, torque)) std::cout << "转矩反馈     : " << fixed(torque * 0.1, 1) << " % 额定\n";
    uint16_t ia = 0, ib = 0, ic = 0;
    if (rd(s, 0x200B, 0x12, ia) && rd(s, 0x200B, 0x13, ib) && rd(s, 0x200B, 0x14, ic))
        std::cout << "相电流       : A=" << fixed(ia * 0.01, 2) << " B=" << fixed(ib * 0.01, 2)
                  << " C=" << fixed(ic * 0.01, 2) << " A\n";

    std::cout << "单位         : 608Fh=" << fixed(m.units().incrementsPerMotorTurn, 1)
              << " inc/圈, 6091h=" << fixed(m.units().electronicGear, 4)
              << ", 机械减速比=" << fixed(m.units().mechanicalReduction, 3)
              << ", 每转用户单位=" << fixed(m.units().unitsPerMotorTurn(), 1) << '\n';

    int32_t lo = 0, hi = 0;
    if (rd(s, 0x607D, 1, lo) && rd(s, 0x607D, 2, hi))
        std::cout << "软件限位     : " << lo << " .. " << hi << " UU\n";

    uint16_t node = 0, baud = 0;
    if (rd(s, 0x200C, 0x02, node)) std::cout << "节点号       : " << node << '\n';
    if (rd(s, 0x200C, 0x03, baud)) std::cout << "波特率代码   : " << baud << "（8 = 1 Mbps）\n";
    uint16_t dog = 0;
    if (rd(s, 0x200C, 0x1B, dog) && dog) std::cout << "通信看门狗   : " << dog << " ms（程序会自动喂狗）\n";

    std::cout << "程序目标转速 : " << fixed(m.targetRpm(), 1) << " rpm\n";
}

void printErrors(psmp::Servo& m) {
    auto& s = m.sdo();
    uint16_t sw = s.read<uint16_t>(0x6041);
    uint16_t err = 0;
    rd(s, 0x603F, 0, err);
    std::cout << "\n== 故障信息 ==\n";
    std::cout << "状态字 6041h : " << psmp::hex(sw, 4) << "  " << psmp::stateName(sw) << '\n';
    std::cout << "故障位 bit3  : " << ((sw & 0x0008) ? "1（驱动器处于故障状态）" : "0（无故障状态）") << '\n';
    std::cout << "警告位 bit7  : " << ((sw & 0x0080) ? "1（有警告）" : "0") << '\n';
    std::cout << "当前错误码   : " << psmp::hex(err, 4) << "  " << psmp::faultText(err) << '\n';
    if (err && psmp::faultHint(err)) std::cout << "排查建议     : " << psmp::faultHint(err) << '\n';

    std::vector<psmp::Alarm> list = m.alarms();
    if (list.empty()) {
        std::cout << "报警队列 1003h: 空\n";
    } else {
        std::cout << "报警队列 1003h（第 1 条为最早，最多 16 条）:\n";
        for (size_t i = 0; i < list.size(); ++i) {
            const auto& a = list[i];
            std::cout << "  [" << i + 1 << "] 报警码 " << psmp::hex(a.raw, 8) << " 故障码 " << psmp::hex(a.code, 4)
                      << " " << psmp::faultText(a.code) << "\n"
                      << "      故障反应=" << reactionName(a.reaction)
                      << "，故障消除后自动复位=" << (a.autoReset ? "允许" : "不允许（需 clr）") << '\n';
        }
    }

    auto& c = m.sdo();
    if (c.hasEmcy())
        std::cout << "最近 EMCY    : 错误码 " << psmp::hex(c.lastEmcyCode(), 4) << "，错误寄存器 "
                  << psmp::hex(c.lastEmcyRegister(), 2) << "，共收到 " << c.emcyCount() << " 条\n";

    if ((sw & 0x0008) || err) std::cout << "处理：排除原因后执行 clr 清除报警，然后可重新控制电机。\n";
}

void printLimits(psmp::Servo& m) {
    psmp::SpeedLimits lim = m.speedLimits();
    std::cout << "\n== 速度限值（rpm）==\n";
    std::cout << "程序硬限         : " << fixed(lim.hardCap, 0) << "（PSMP6040D 额定转速）\n";
    std::cout << "607Fh 最大轮廓速度: " << lim.profile607F << " 用户单位/s"
              << (lim.rpmFrom607F > 0 ? "（≈ " + fixed(lim.rpmFrom607F, 2) + " rpm）" : "") << '\n';
    std::cout << "6080h 电机最大速度: " << lim.speed6080 << " rpm\n";
    std::cout << "2000h:0Fh 最大转速: " << lim.max2000_0F << " rpm\n";
    std::cout << "2006h:0Ah/0Bh     : 正 " << lim.fwd2006_0A << " / 反 " << lim.rev2006_0B << " rpm\n";
    std::cout << "=> 允许正转 " << fixed(lim.positive, 2) << " rpm，允许反转 " << fixed(lim.negative, 2)
              << " rpm\n";
    std::cout << "修改 607Fh 用 smax <rpm>（需失能，仅 RAM，重启后恢复）。\n";
}

void printUnits(psmp::Servo& m) {
    std::cout << "\n== 单位换算 ==\n";
    std::cout << "编码器分辨率 608Fh : " << fixed(m.units().incrementsPerMotorTurn, 1) << " inc/电机圈\n";
    std::cout << "电子传动比 6091h   : " << fixed(m.units().electronicGear, 6) << "\n";
    std::cout << "机械减速比（外部） : " << fixed(m.units().mechanicalReduction, 4) << "\n";
    std::cout << "每电机圈用户单位   : " << fixed(m.units().unitsPerMotorTurn(), 3) << " UU\n";
    std::cout << "每输出圈用户单位   : " << fixed(m.units().unitsPerOutputTurn(), 3) << " UU\n";
    std::cout << "换算：60FFh(用户单位/s) = rpm × " << fixed(m.units().unitsPerMotorTurn() / 60.0, 3) << "\n";
    std::cout << "     3000 rpm 对应 60FFh = " << m.units().velocityFromRpm(3000.0) << "\n";
}

// 速度模式准备：保持 PV(3)/VM(2) 现状，位置模式则自动切到 PV；必要时自动使能（松闸）
// quiet = true 时只做配置、不打印过程（f / r / v 用，输出压成一行）
bool prepareVelocity(psmp::Servo& m, double acc, double dec, bool quiet = false) {
    const bool velocityMode = m.mode() == 3 || m.mode() == 2;
    if (m.configured() && !velocityMode) {
        if (!quiet) std::cout << "当前为位置模式，先失能再切换到速度模式 ...\n";
        m.disable();
    }
    if (!m.configured() || !velocityMode) {
        if (!quiet)
            std::cout << "配置轮廓速度模式 PV（加速度 " << fixed(acc, 0) << " / " << fixed(dec, 0) << " rpm/s）...\n";
        m.configure(3, acc, dec);
    }
    uint16_t sw = m.statusword();
    if (sw & 0x0008) throw std::runtime_error("驱动器处于故障状态，请先 err 查看原因，再 clr 复位");
    bool enabledNow = false;
    if ((sw & 0x006F) != 0x0027) {
        if (!quiet) std::cout << "电机未使能，自动使能（松闸）...\n";
        m.enable();
        enabledNow = true;
    }
    return enabledNow;
}

void preparePosition(psmp::Servo& m, double acc, double dec) {
    if (m.configured() && m.mode() != 1) {
        std::cout << "当前为速度模式，先失能再切换到位置模式 ...\n";
        m.disable();
    }
    if (!m.configured() || m.mode() != 1) {
        std::cout << "配置轮廓位置模式 PP ...\n";
        m.configure(1, acc, dec);
    }
    uint16_t sw = m.statusword();
    if (sw & 0x0008) throw std::runtime_error("驱动器处于故障状态，请先 err 查看原因，再 clr 复位");
    if ((sw & 0x006F) != 0x0027) {
        std::cout << "电机未使能，自动使能 ...\n";
        m.enable();
    }
}

// 一行故障摘要：只在真有故障时打印，给出 603Fh 码 + 中文原因 + 建议 + 处理动作。
// 所有失败路径（f/r/sf/stop 抛异常）都会调用它，保证"出问题能看见是什么问题"。
void printFaultBrief(psmp::Servo& m) {
    uint16_t sw = 0;
    uint16_t err = 0;
    bool haveSw = true;
    try {
        sw = m.statusword();
    } catch (...) {
        haveSw = false;
    }
    try {
        err = m.sdo().read<uint16_t>(0x603F);
    } catch (...) {
    }
    if (!haveSw) return;                       // 通信断时由 brakeOnFailure 报
    if (!(sw & 0x0008) && !err) return;        // 没故障，不啰嗦
    if (err) {
        std::cout << "  ！故障码 603Fh = " << psmp::hex(err, 4) << "  " << psmp::faultText(err) << '\n';
        if (psmp::faultHint(err)) std::cout << "  ！原因/建议：" << psmp::faultHint(err) << '\n';
    } else {
        std::cout << "  ！状态字 bit3 = 1，但 603Fh 为 0：固件未给出故障码，请在 NiMStudio 看报警记录\n";
    }
    try {
        auto list = m.alarms();
        if (!list.empty() && list.back().code != err)
            std::cout << "  ！最近一条报警 1003h：" << psmp::hex(list.back().code, 4) << " "
                      << psmp::faultText(list.back().code) << '\n';
    } catch (...) {
    }
    std::cout << "  ！处理：排除原因后输入 clr 复位，再重新 f / r\n";
}

// 出错兜底：能通信就减速并失能，让抱闸闭合；连通信都断了就直接发快速停机
void brakeOnFailure(psmp::Servo& m) {    uint16_t sw = 0;
    try {
        sw = m.statusword();
    } catch (...) {
        m.sdo().bestEffortQuickStop();
        std::cout << "  安全处理：通信异常，已尽力发送快速停机（抱闸随驱动器失能闭合）。\n";
        return;
    }
    if (!psmp::operationEnabled(sw)) return;  // 本来就没使能，抱闸已是闭合状态
    try {
        m.halt(2000);
    } catch (...) {
    }
    try {
        m.disable();
        std::cout << "  安全处理：已减速并失能，抱闸闭合。\n";
    } catch (...) {
        m.sdo().bestEffortQuickStop();
        std::cout << "  安全处理：失能失败，已发送快速停机。\n";
    }
}

class Console {
public:
    bool line(std::string& out, psmp::Servo& motor) {
        auto nextCheck = psmp::Clock::now();
        while (!gInterrupted) {
            auto pos = pending_.find('\n');
            if (pos != std::string::npos) {
                out = pending_.substr(0, pos);
                pending_.erase(0, pos + 1);
                return true;
            }
            if (eof_) {
                if (pending_.empty()) return false;
                out = std::move(pending_);
                pending_.clear();
                return true;
            }
            if (psmp::Clock::now() >= nextCheck) {
                // 空闲监控：每 200 ms 读一次状态字。运行中若驱动器报故障（bit3）或突然失能，
                // 不能等用户敲下一条命令才显示——那可能是负载已经在掉了。
                try {
                    uint16_t sw = motor.statusword();
                    if (sw & 0x0008) {
                        uint16_t err = 0;
                        try {
                            err = motor.sdo().read<uint16_t>(0x603F);
                        } catch (const std::exception&) {
                        }
                        if (err != lastFaultCode_) {
                            lastFaultCode_ = err;
                            std::cout << "\n！运行中报警"
                                      << (err ? std::string("：603Fh=") + psmp::hex(err, 4) + " " +
                                                    psmp::faultText(err)
                                              : std::string("（bit3=1，603Fh=0，固件未给码）"))
                                      << "\n  ！电机已按故障反应停机。输入 err 看详情，排除原因后 clr 复位再 f / r\n"
                                      << "psmp> " << std::flush;
                        }
                    } else {
                        lastFaultCode_ = 0xFFFF;  // 故障解除，允许下次再报
                        // 下坠看门狗：使能中，但实测转速与指令方向相反；或指令为 0 而轴仍在转。
                        // 两者都说明负载已经推着轴走、伺服没托住。垂直轴上这是最危险的工况之一，
                        // 不能等到用户敲命令才发现。
                        if (psmp::operationEnabled(sw)) {
                            try {
                                const double vt = motor.targetRpm();
                                const double va = motor.motorRpm();
                                const bool reversed =
                                    (std::abs(vt) > 1.0 && va * vt < 0 && std::abs(va) > 15.0);
                                const bool drifting = (std::abs(vt) <= 1.0 && std::abs(va) > 15.0);
                                if ((reversed || drifting) && !sagReported_) {
                                    sagReported_ = true;
                                    std::cout << "\n！检测到负载下坠：指令 " << fixed(vt, 0) << " rpm，实测 "
                                              << fixed(va, 0) << " rpm（"
                                              << (drifting ? "指令为零但轴在转" : "方向与指令相反")
                                              << "）\n  ！伺服没托住负载。立即输入 sf 或 dis 让抱闸接管；"
                                                 "装负载后请做 200Ah:1Fh 重力预设辨识\n"
                                              << "psmp> " << std::flush;
                                } else if (!reversed && !drifting) {
                                    sagReported_ = false;
                                }
                            } catch (const std::exception&) {
                            }
                        }
                    }
                } catch (const std::exception&) {
                    // 空闲时读状态失败不退出，等用户命令时再报错
                }
                try {
                    motor.pollHealth();
                } catch (const std::exception&) {
                }
                nextCheck = psmp::Clock::now() + std::chrono::milliseconds(200);
            }
            pollfd p{STDIN_FILENO, POLLIN, 0};
            int ready = ::poll(&p, 1, 100);
            if (ready < 0) {
                if (errno == EINTR) continue;
                throw std::runtime_error("读取终端输入失败");
            }
            if (p.revents & (POLLIN | POLLHUP)) {
                char buf[256];
                auto n = ::read(STDIN_FILENO, buf, sizeof(buf));
                if (n > 0) pending_.append(buf, size_t(n));
                else if (n == 0) eof_ = true;
                else if (errno != EINTR) throw std::runtime_error("读取终端输入失败");
                if (pending_.size() > 8192) throw std::runtime_error("输入行过长");
            }
        }
        return false;
    }

private:
    std::string pending_;
    bool eof_ = false;
    uint16_t lastFaultCode_ = 0xFFFF;  // 已提示过的故障码，避免每 200 ms 刷屏
    bool sagReported_ = false;         // 下坠告警只打一次，恢复正常后复位
};

double number(const std::string& text) {
    size_t used = 0;
    double v = std::stod(text, &used);
    if (used != text.size() || !std::isfinite(v)) throw std::invalid_argument("不是合法数字：" + text);
    return v;
}

}  // namespace

int main(int argc, char** argv) {
    std::string iface = "can0";
    unsigned node = 1;
    double reduction = 1.0;
    try {
        if (argc > 1 && (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help")) {
            std::cout << "用法: psmp6040 [CAN接口=can0] [节点号=1] [机械减速比=1]\n";
            help();
            return 0;
        }
        if (argc > 1) iface = argv[1];
        if (argc > 2) {
            double v = number(argv[2]);
            if (v < 1 || v > 127 || std::floor(v) != v) throw std::invalid_argument("节点号必须是 1..127 的整数");
            node = unsigned(v);
        }
        if (argc > 3) {
            reduction = number(argv[3]);
            if (!(reduction > 0)) throw std::invalid_argument("机械减速比必须大于 0");
        }
        if (argc > 4) throw std::invalid_argument("参数过多");
    } catch (const std::exception& e) {
        std::cerr << "参数错误：" << e.what() << '\n';
        return 1;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
#ifdef SIGHUP
    std::signal(SIGHUP, onSignal);    // 关闭终端窗口 / SSH 掉线：同样先停车再失能
#endif
#ifdef SIGQUIT
    std::signal(SIGQUIT, onSignal);
#endif
#ifdef SIGPIPE
    std::signal(SIGPIPE, SIG_IGN);    // 终端已关时写提示失败不要终止进程，否则会跳过停车流程
#endif

    try {
        psmp::SocketCan bus(iface);
        psmp::Servo motor(bus, node, reduction, 300, [] { return gInterrupted != 0; });

        std::cout << "PSMP6040D-CANopen 测试程序\n";
        std::cout << "接口 " << iface << "，节点 " << node << "，机械减速比 " << fixed(reduction, 3)
                  << "，SDO 超时 300 ms\n";
        std::cout << "协议：CANopen CiA402（SDO 读写，600h+ID / 580h+ID），经典 CAN 标准帧\n";
        std::cout << "调优参数：acc 10000 / dec 3000 / fastdec 6000 rpm/s，抱闸延时 400 ms\n\n";

        try {
            motor.refreshUnits();
            uint16_t sw = motor.statusword();
            std::cout << "已连接：状态字 " << psmp::hex(sw, 4) << "，状态 " << psmp::stateName(sw) << '\n';
            printStatus(motor);

            // 启动自检：抱闸参数是否仍是调优值（PWM 100 %、断电延时 400 ms）。
            // 这里只写"参数"、不发任何运动指令；且必须处于失能态才写（手册要求停机生效）。
            if (!psmp::operationEnabled(sw)) {
                int fixedCnt = 0;
                try {
                    if (motor.sdo().readAny(0x2002, 0x04).value != 100) {
                        motor.sdo().write<uint16_t>(0x2002, 0x04, 100);
                        ++fixedCnt;
                    }
                    if (motor.sdo().readAny(0x2002, 0x0A).value != 400) {
                        motor.sdo().write<uint16_t>(0x2002, 0x0A, 400);
                        ++fixedCnt;
                    }
                } catch (const std::exception&) {
                }
                if (fixedCnt > 0)
                    std::cout << "抱闸参数已校正为 100 % / 400 ms（本次仅 RAM，输入 save 可断电保留）\n";
            }
        } catch (const std::exception& e) {
            std::cout << "提示：暂未与驱动器建立通信。\n  " << e.what() << "\n";
            std::cout << "  若电机尚未接线，可先熟悉命令；接好线、设好波特率后输入 st 重试。\n";
        }

        help();

        // 最终调优参数（本机 2000 rpm 实测得出，见 README §5.4）：
        //   acc 10000  ：起步 0→2000 rpm 约 200 ms，加速无回馈过压风险，是纯收益
        //   dec 3000   ：普通 stop 的减速斜坡，2000 rpm 约 0.67 s
        //   fastdec 6000：sf 快停斜坡，再高收益递减且逼近过压
        double acc = 10000.0;
        double dec = 3000.0;
        double fastDec = 6000.0;  // 6085h：sf 快停专用，独立于 dec
        // sf 判定"已停稳"的转速阈值：本固件 150 rpm 以下收尾要 400 ms 左右，低于这个阈值时
        // 人耳已听不出转动，再等它爬到 0 就是"停顿一拍"。20 rpm 约等于输出轴 2 rpm（10:1）。
        double sfZeroRpm = 20.0;
        std::string line;
        Console console;
        while (!gInterrupted && (std::cout << "\npsmp> " << std::flush) && console.line(line, motor)) {
            std::istringstream in(line);
            std::string cmd, token;
            in >> cmd;
            if (cmd.empty()) continue;
            std::vector<std::string> rawArgs;
            while (in >> token) rawArgs.push_back(token);
            std::vector<double> args;
            try {
                auto need = [&](size_t lo, size_t hi) {
                    if (rawArgs.size() < lo || rawArgs.size() > hi)
                        throw std::invalid_argument("参数个数不对，输入 h 查看帮助");
                    args.clear();
                    for (const auto& a : rawArgs) args.push_back(number(a));
                };

                if (cmd == "q" || cmd == "quit" || cmd == "exit") {
                    break;
                } else if (cmd == "h" || cmd == "help" || cmd == "?") {
                    help();
                } else if (cmd == "st" || cmd == "status") {
                    printStatus(motor);
                } else if (cmd == "e" || cmd == "err" || cmd == "error") {
                    printErrors(motor);
                } else if (cmd == "lim" || cmd == "limit") {
                    printLimits(motor);
                } else if (cmd == "unit" || cmd == "units") {
                    motor.refreshUnits();
                    printUnits(motor);
                } else if (cmd == "node") {
                    std::cout << "节点号 " << motor.sdo().node() << "，接口 " << iface << '\n';
                } else if (cmd == "p" || cmd == "pos") {
                    int32_t pos = motor.positionRaw();
                    std::cout << "位置 6064h = " << pos << " UU";
                    if (motor.units().unitsPerOutputTurn() > 0)
                        std::cout << "，输出轴 " << fixed(motor.units().degreesFromPosition(pos), 2) << " deg";
                    std::cout << '\n';
                } else if (cmd == "s" || cmd == "sp" || cmd == "speed") {
                    const double motorRpm = motor.motorRpm();
                    const double reduction = motor.units().mechanicalReduction;
                    std::cout << "电机轴转速 " << fixed(motorRpm, 2) << " rpm";
                    if (reduction != 1.0)
                        std::cout << "（输出轴 " << fixed(motorRpm / reduction, 2) << " rpm，减速比 "
                                  << fixed(reduction, 3) << "）";
                    std::cout << "，目标 " << fixed(motor.targetRpm(), 1) << " rpm（电机轴）\n";
                } else if (cmd == "pv" || cmd == "vm") {
                    const bool isVm = (cmd == "vm");
                    if (!rawArgs.empty()) {
                        need(2, 2);
                        acc = args[0];
                        dec = args[1];
                    }
                    if (acc <= 0 || dec <= 0) throw std::invalid_argument("加减速度必须为正");
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027) {
                        std::cout << "当前使能中，先失能再配置 ...\n";
                        motor.disable();
                    }
                    motor.configure(isVm ? 2 : 3, acc, dec);
                    if (isVm) {
                        std::cout << "VM 速度模式已配置（6042h 定目标速度，6048h/6049h = " << fixed(acc, 0)
                                  << " rpm / 1 s），电机失能。输入 en 或直接 f/r。\n";
                        std::cout << "  注意：VM 下停机靠 halt 位（605Dh=1，停机后保持抱机），"
                                     "6042h 写 0 可能被 6046h 最小值拒绝。\n";
                    } else {
                        std::cout << "PV 已配置（加减速度 " << fixed(acc, 0) << "/" << fixed(dec, 0)
                                  << " rpm/s），电机失能。输入 en 使能。\n";
                    }
                } else if (cmd == "pp") {
                    if (!rawArgs.empty()) {
                        need(2, 2);
                        acc = args[0];
                        dec = args[1];
                    }
                    if (acc <= 0 || dec <= 0) throw std::invalid_argument("加减速度必须为正");
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027) {
                        std::cout << "当前使能中，先失能再配置 ...\n";
                        motor.disable();
                    }
                    motor.configure(1, acc, dec);
                    std::cout << "PP 已配置，电机失能。输入 en 使能，再用 abs/rel 定位。\n";
                } else if (cmd == "en" || cmd == "enable") {
                    if (!motor.configured()) {
                        std::cout << "尚未配置模式，默认配置 PV ...\n";
                        motor.configure(3, acc, dec);
                    }
                    motor.enable();
                    std::cout << "已使能，目标速度 0。\n";
                } else if (cmd == "dis" || cmd == "disable") {
                    motor.disable();
                    std::cout << "已失能，抱闸闭合锁轴（" << psmp::hex(motor.statusword(), 4) << "）。\n";
                } else if (cmd == "stop") {
                    if (!motor.configured()) throw std::runtime_error("尚未配置运行模式");
                    uint16_t sw0 = motor.statusword();
                    if (!psmp::operationEnabled(sw0)) {
                        // 不在使能态：正常情况抱闸已闭合、电机已停；但要核实是否真的停了
                        std::cout << "驱动器不在使能态（状态字 " << psmp::hex(sw0, 4) << " "
                                  << psmp::stateName(sw0) << "），抱闸已闭合，无需减速停车。\n";
                        double v = 0;
                        try {
                            v = std::abs(motor.motorRpm());
                        } catch (...) {
                        }
                        if (v > 3.0)
                            std::cout << "！但实测转速仍有 " << fixed(v, 1)
                                      << " rpm：驱动器实际未失能或抱闸未抱住，请立即断开 48V 驱动电源检查。\n";
                        else
                            std::cout << "当前实际转速 " << fixed(v, 1) << " rpm。\n";
                        continue;
                    }
                    // 高空/垂直轴逻辑：先按减速度减到 0，再离开使能态 → 抱闸立即闭合
                    std::cout << "减速停车 ...\n";
                    // 先把驱动器里的 6084h 摊开给用户看：减速慢十有八九是它被改小了或没写进去
                    if (gDetail) {
                        double rpmNow = 0;
                        try {
                            rpmNow = std::abs(motor.motorRpm());
                        } catch (...) {
                        }
                        try {
                            const uint32_t decUu = motor.sdo().read<uint32_t>(0x6084);
                            const double uppt = motor.units().unitsPerMotorTurn();
                            const double decRpm = uppt > 0 ? double(decUu) * 60.0 / uppt : 0.0;
                            if (decRpm > 0)
                                std::cout << "  [详细] 6084h 实际斜坡 = " << fixed(decRpm, 0) << " rpm/s，"
                                          << fixed(rpmNow, 0) << " rpm 预计 "
                                          << fixed(rpmNow / decRpm, 2) << " s 减到 0\n";
                            else
                                std::cout << "！6084h 读数为 0 或单位未刷新，无法估算减速时间\n";
                        } catch (const std::exception&) {
                            std::cout << "！读不到 6084h，无法确认斜坡\n";
                        }
                    }
                    const auto tStop = psmp::Clock::now();
                    motor.halt();
                    motor.disableFast();
                    const auto msStop = std::chrono::duration_cast<std::chrono::milliseconds>(
                                            psmp::Clock::now() - tStop).count();
                    uint16_t sw = motor.statusword();
                    if (psmp::operationEnabled(sw))
                        std::cout << "！转速已到 0，但驱动器仍在使能（状态字 " << psmp::hex(sw, 4)
                                  << "）：抱闸未闭合，请立即 dis，必要时断 48V\n";
                    else
                        std::cout << "→ 已停稳并抱闸，停车耗时 " << msStop
                                  << " ms。可直接 f/r 重新起步。\n";
                } else if (cmd == "sf" || cmd == "stopfast") {
                    uint16_t sw = motor.statusword();
                    if (!psmp::operationEnabled(sw)) {
                        std::cout << "驱动器不在使能态（状态字 " << psmp::hex(sw, 4)
                                  << "），抱闸已闭合，无需快停。\n";
                        continue;
                    }
                    // 默认走手册指定的 halt 位；`sf 60ff` 可切到 60FFh=0 路径做对比（实测两者耗时相同）
                    const bool useHalt = rawArgs.empty() || rawArgs[0] != "60ff";
                    const auto rep = motor.stopFast(fastDec, 0, useHalt, sfZeroRpm);
                    const double uppt = motor.units().unitsPerMotorTurn();
                    const double driftDeg = (rep.posObserved && uppt > 0)
                                                ? double(rep.posDeltaUu) / uppt * 360.0
                                                : 0.0;
                    const double absDeg = std::abs(driftDeg);

                    // 交接漂移偏大时不要急着下结论：空载实测散布 -0.09~-0.62°，同一台机器随机波动。
                    // 再静置 800 ms 读一次位置，能区分两种完全不同的情况：
                    //   ① 位移只发生在失能交接瞬间、之后纹丝不动 → 抱闸已咬实，空载正常；
                    //   ② 静置仍在缓慢下滑 → 抱闸真的没咬住，垂直轴必须马上处理。
                    bool holdVerified = false;  // 静置复核：已咬实
                    bool slipping = false;      // 静置复核：仍在下滑
                    double holdDeg = 0.0;
                    if (rep.posObserved && absDeg >= 0.3) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(150));
                        int32_t p1 = 0, p2 = 0;
                        bool ok = false;
                        try {
                            p1 = motor.sdo().read<int32_t>(0x6064);
                            std::this_thread::sleep_for(std::chrono::milliseconds(800));
                            p2 = motor.sdo().read<int32_t>(0x6064);
                            ok = true;
                        } catch (const std::exception&) {
                        }
                        if (ok && uppt > 0) {
                            holdDeg = double(p2 - p1) / uppt * 360.0;
                            if (std::abs(holdDeg) < 0.05) {
                                holdVerified = true;  // 800 ms 内不到 0.05°（≈18 UU），认定已锁死
                            } else {
                                slipping = true;
                            }
                        }
                    }

                    // 正常只给一行结论；异常才多打一行提示。完整诊断见 detail。
                    std::cout << "→ 已停稳并抱闸，合计 " << (rep.rampMs + rep.brakeMs) << " ms（减速 "
                              << rep.rampMs << " + 断电 " << rep.brakeMs << "）";
                    if (rep.posObserved)
                        std::cout << "；交接漂移 " << rep.posDeltaUu << " UU（" << fixed(driftDeg, 2) << "°，"
                                  << (absDeg < 0.1 ? "正常"
                                                   : (absDeg < 0.3 ? "背隙级"
                                                                   : (slipping ? "静置仍在下滑" : "交接位移")))
                                  << "）";
                    std::cout << "。可直接 f/r 重新起步。\n";
                    if (holdVerified)
                        std::cout << "  静置 0.8 s 位置没变（" << fixed(holdDeg, 3)
                                  << "°）：抱闸已咬实，位移只发生在失能交接那一下，空载属正常。\n";

                    if (rep.brakeFunc >= 0 && rep.brakeFunc != 30)
                        std::cout << "  ！2004h:05h=" << rep.brakeFunc
                                  << "（非 30，自动抱闸可能没启用，抱闸未必闭合）\n";
                    else if (rep.brakeFunc < 0)
                        std::cout << "  ！2004h:05h 读不到，请自行确认自动抱闸已启用\n";
                    // 静置复核判定为"仍在下滑"时，这条才是真要命的，优先说
                    if (slipping)
                        std::cout << "  ！静置 0.8 s 仍在下滑 " << fixed(holdDeg, 3)
                                  << "°：抱闸没咬实，垂直轴不能这样用——先查抱闸间隙/摩擦片、"
                                     "2002h:04h 占空比与 200Ah:1Fh 重力预设\n";
                    else if (rep.posObserved && absDeg >= 0.8 && !holdVerified)
                        std::cout << "  ！漂移明显偏大，抱闸可能没咬实：查 200Ah:1Fh（重力预设，现为 0）、"
                                     "抱闸间隙与摩擦片\n";
                    else if (rep.posObserved && absDeg >= 0.3 && !holdVerified) {
                        if (rep.brakeDelayMs >= 0 && rep.brakeDelayMs < 300)
                            std::cout << "  ！漂移偏大：延时 " << rep.brakeDelayMs
                                      << " ms 偏短（实测 150 ms 时 -0.26°、400 ms 时 -0.09°），调回 300~400\n";
                        else
                            std::cout << "  ！漂移偏大（延时已 " << rep.brakeDelayMs
                                      << " ms）：多为新摩擦片磨合或 200Ah:1Fh 重力预设未开，装负载后复核\n";
                    }

                    if (gDetail) {
                        std::cout << "  [详细] 减速路径 "
                                  << (rep.usedHalt ? "6040h=0x010F（halt 位，低速段收尾慢）"
                                                   : "60FFh=0（与 stop 同路，走 6084h 快停值，收尾短）")
                                  << "\n";
                        std::cout << "  [详细] 斜坡设定 " << fixed(rep.decUsed, 0) << " rpm/s"
                                  << "（6085h=" << rep.dec6085 << "，6084h=" << rep.dec6084
                                  << "，605Dh 回读 "
                                  << (rep.haltMode < 0 ? std::string("失败") : std::to_string(rep.haltMode))
                                  << "）\n";
                        std::cout << "  [详细] 60C6h 最大减速度 = " << rep.maxDec6086
                                  << "；曲线类型 6086h=" << rep.rampType
                                  << (rep.rampType == 0 ? "（梯形）" : (rep.rampType == 3 ? "（S 曲线）" : ""))
                                  << "\n";
                        if (rep.midMs > 0)
                            std::cout << "  [详细] 拆解 " << fixed(rep.rpmStartMeas, 0) << "→150 rpm 用 "
                                      << rep.midMs << " ms（斜坡主体）；150→0 rpm 用 " << rep.tailMs
                                      << " ms（固件零速收敛，改减速度压不下去）\n";
                        if (rep.decMeasured > 0)
                            std::cout << "  [详细] 实测减速度 ≈ " << fixed(rep.decMeasured, 0) << " rpm/s（"
                                      << (rep.decUsed > 0
                                              ? std::to_string(static_cast<int>(rep.decMeasured * 100 / rep.decUsed))
                                              : std::string("?"))
                                      << "% 设定）\n";
                        std::cout << "  [详细] 零速判据 606Ch 连续 3 次 ≤" << fixed(rep.zeroRpmUsed, 0)
                                  << " rpm（不等 6041h bit12；该位确认时"
                                  << (rep.bit12Zero ? "已置位，说明它不是瓶颈" : "仍未置位，已跳过它")
                                  << "）\n";
                        std::cout << "  [详细] 失能→断电 " << rep.brakeMs << " ms 来自 2002h:0Ah="
                                  << rep.brakeDelayMs << " ms（抱闸在失能瞬间已机械闭合，这段是电机继续托住负载）\n";
                    }

                    // 最后一道确认：失能 + 抱闸闭合是否真的发生了。没确认就直说，别让用户以为安全了。
                    uint16_t swEnd = 0;
                    bool swOk = true;
                    try {
                        swEnd = motor.statusword();
                    } catch (const std::exception&) {
                        swOk = false;
                    }
                    if (!swOk)
                        std::cout << "  ！停后读不到状态字（通信异常）：无法确认抱闸，请立即 st 或断电检查\n";
                    else if (psmp::operationEnabled(swEnd))
                        std::cout << "  ！失能未确认（状态字 " << psmp::hex(swEnd, 4)
                                  << " 仍在使能）：抱闸可能没闭合，请立刻 dis，必要时断 48V\n";
                } else if (cmd == "fastdec") {
                    need(1, 1);
                    if (args[0] < 100 || args[0] > 1000000)
                        throw std::out_of_range("快停减速度需在 100..1000000 rpm/s 之间");
                    if ((motor.statusword() & 0x006F) == 0x0027)
                        throw std::runtime_error("请先 stop 失能，再写 6085h");
                    fastDec = args[0];
                    motor.refreshUnits();
                    const uint32_t uu = motor.units().accelFromRpmPerSec(fastDec);
                    motor.sdo().write<uint32_t>(0x6085, 0, uu);
                    const uint32_t back = motor.sdo().read<uint32_t>(0x6085);
                    const double uppt = motor.units().unitsPerMotorTurn();
                    std::cout << "6085h 快停减速度写入 " << uu << "，回读 " << back << "（≈ "
                              << fixed(uppt > 0 ? double(back) * 60.0 / uppt : 0.0, 0) << " rpm/s）\n";
                    std::cout << "  6085h 不受 60C6 限制，可以设得比 6084h 大；stop 的普通斜坡不受影响。\n"
                                 "  仅 RAM，要断电保留请 save。\n";
                } else if (cmd == "sfrpm") {
                    need(1, 1);
                    if (args[0] < 2 || args[0] > 100)
                        throw std::out_of_range("停稳阈值需在 2..100 rpm 之间（建议 15~30）");
                    sfZeroRpm = args[0];
                    std::cout << "sf 停稳阈值 = " << fixed(sfZeroRpm, 0)
                              << " rpm（转速降到该值并连续 3 次确认后即失能抱闸）\n"
                                 "  调高 = 更贴近\"听起来停住\"就抱闸，但抱闸要接住这点残余转速；\n"
                                 "  调低 = 更平顺，但停住与抱闸之间会有可见间隔。装减速机后按输出轴感受取 10~20。\n";
                } else if (cmd == "hold") {
                    if (!motor.configured()) throw std::runtime_error("尚未配置运行模式");
                    motor.halt();
                    std::cout << "已停机，保持使能（抱闸不闭合，靠伺服电流锁轴）。\n";
                } else if (cmd == "curve") {
                    need(1, 1);
                    if (args[0] != 0 && args[0] != 3)
                        throw std::out_of_range("只支持 0（梯形，最快）或 3（S 曲线，最柔）");
                    if ((motor.statusword() & 0x006F) == 0x0027)
                        throw std::runtime_error("请先 stop 失能，再改 6086h");
                    const int16_t want = static_cast<int16_t>(args[0]);
                    motor.sdo().write<int16_t>(0x6086, 0, want);
                    const int16_t back = motor.sdo().read<int16_t>(0x6086);
                    std::cout << "6086h 轮廓斜坡类型写入 " << want << "，回读 " << back;
                    if (back == 0)
                        std::cout << "（梯形：加速/减速段是直线，给多少走多少，起停最快）\n";
                    else
                        std::cout << "（S 曲线：用 60A4h 限制加加速度，起停最柔，但同一减速度下耗时明显更长）\n";
                    std::cout << "  影响 acc/dec/fastdec 的实际耗时，不影响目标值。仅 RAM，要断电保留请 save。\n";
                } else if (cmd == "f" || cmd == "r" || cmd == "v" || cmd == "run") {
                    need(1, 1);
                    double rpm = args[0];
                    if (cmd == "f") {
                        if (rpm <= 0) throw std::invalid_argument("正转转速必须为正数，反转请用 r");
                    } else if (cmd == "r") {
                        if (rpm <= 0) throw std::invalid_argument("反转转速请写正数，例如 r 300");
                        rpm = -rpm;
                    }
                    if (std::abs(rpm) > psmp::Servo::kHardMaxRpm)
                        throw std::out_of_range("转速超出 " + fixed(psmp::Servo::kHardMaxRpm, 0) + " rpm 上限");
                    const auto t0 = psmp::Clock::now();
                    const bool enabledNow = prepareVelocity(motor, acc, dec, true);
                    motor.setRpm(rpm);
                    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                        psmp::Clock::now() - t0).count();
                    const double rampMs = std::abs(rpm) / (acc > 0 ? acc : 3000.0) * 1000.0;
                    std::cout << "→ " << (rpm > 0 ? "正转 " : "反转 ") << fixed(std::abs(rpm), 0) << " rpm"
                              << (enabledNow ? "（已松闸）" : "") << "，约 " << fixed(rampMs, 0)
                              << " ms 到速（acc " << fixed(acc, 0) << "，写入 " << ms << " ms）"
                              << "；停车：stop / sf\n";

                    // 起步确认：写进去 ≠ 真转起来。最多观察 400 ms，专抓三种"看起来成功其实没成"：
                    //   ① 一给速度就报故障（过流/堵转/欠压）  ② 驱动器自己踢出使能（抱闸已闭合）
                    //   ③ 一直不动（抱闸没松、负载卡死、撞限位）。rpm=0 是合法指令，不做确认。
                    if (std::abs(rpm) >= 1.0) {
                        uint16_t swRun = 0;
                        double vSeen = 0.0;
                        bool faulted = false, dropped = false;
                        const auto tConf = psmp::Clock::now() + std::chrono::milliseconds(400);
                        while (psmp::Clock::now() < tConf && !gInterrupted) {
                            try {
                                swRun = motor.statusword();
                            } catch (const std::exception&) {
                                break;  // 通信问题交给上层报
                            }
                            if (swRun & 0x0008) {
                                faulted = true;
                                break;
                            }
                            if ((swRun & 0x006F) != 0x0027) {
                                dropped = true;
                                break;
                            }
                            double v = 0.0;
                            try {
                                v = std::abs(motor.motorRpm());
                            } catch (const std::exception&) {
                            }
                            if (v > vSeen) vSeen = v;
                            // 到速 90% 或已明显转起来就提前结束，不拖慢手感
                            if (v >= std::abs(rpm) * 0.9) break;
                            if (vSeen >= std::max(5.0, std::abs(rpm) * 0.25) && vSeen > 3.0) break;
                            std::this_thread::sleep_for(std::chrono::milliseconds(8));
                        }
                        if (faulted) {
                            printFaultBrief(motor);
                            throw std::runtime_error(
                                "起步即报故障：电机已停机，抱闸随故障闭合。请按上面故障码排查后 clr");
                        }
                        if (dropped) {
                            printFaultBrief(motor);
                            throw std::runtime_error("起步后驱动器意外离开使能态（抱闸已闭合），请用 st / err 查看");
                        }
                        if (vSeen < 1.0)
                            std::cout << "  ！已下发但 400 ms 内没检测到转动：抱闸未松 / 负载卡住 / 撞限位 / 目标过低\n";
                    }
                } else if (cmd == "acc" || cmd == "dec") {
                    need(1, 1);
                    if (args[0] <= 0) throw std::invalid_argument("必须为正数");
                    if (args[0] > 30000)
                        throw std::out_of_range("加减速度建议不超过 30000 rpm/s（再高只会触发过流/过压）");
                    if (cmd == "acc") acc = args[0]; else dec = args[0];
                    // 已配置速度模式且当前失能：直接重写 6083h/6084h，让新斜率立刻生效，
                    // 不用再手动 pv 一遍（垂直轴调完减速就能马上试停）。
                    const bool velocityMode = (motor.mode() == 2 || motor.mode() == 3);
                    uint16_t stBits = motor.statusword() & 0x006F;
                    if (motor.configured() && velocityMode && stBits != 0x0027 && stBits != 0x0007) {
                        motor.configure(motor.mode(), acc, dec);
                        std::cout << "已写入驱动器：加速度 " << fixed(acc, 0) << " / 减速度 " << fixed(dec, 0)
                                  << " rpm/s（当前失能，直接 f/r 起步即可）。\n";
                    } else if (motor.configured() && velocityMode) {
                        std::cout << "已记录加速度 " << fixed(acc, 0) << " / 减速度 " << fixed(dec, 0)
                                  << " rpm/s。电机在使能中，先 stop 再设置才会立即生效。\n";
                    } else {
                        std::cout << "已记录加速度 " << fixed(acc, 0) << " / 减速度 " << fixed(dec, 0)
                                  << " rpm/s，下次 f/r 配置模式时写入。\n";
                    }
                } else if (cmd == "smax") {
                    need(1, 1);
                    double rpm = args[0];
                    if (rpm <= 0 || rpm > psmp::Servo::kHardMaxRpm)
                        throw std::out_of_range("必须在 0.." + fixed(psmp::Servo::kHardMaxRpm, 0) + " rpm 之间");
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027) throw std::runtime_error("请先 dis 失能再改限值");
                    motor.refreshUnits();
                    uint32_t uu = motor.units().velocityFromRpm(rpm);
                    motor.sdo().write<uint32_t>(0x607F, 0, uu);
                    uint32_t back = motor.sdo().read<uint32_t>(0x607F);
                    motor.invalidateLimits();
                    std::cout << "607Fh 写入 " << uu << "，回读 " << back << "（≈ "
                              << fixed(motor.units().rpmFromVelocity(back), 2) << " rpm）\n";
                } else if (cmd == "abs" || cmd == "rel") {
                    need(2, 3);
                    double deg = args[0];
                    double rpm = std::abs(args[1]);
                    double seconds = args.size() == 3 ? args[2] : 30.0;
                    if (rpm <= 0) throw std::invalid_argument("定位速度必须为正");
                    if (seconds <= 0 || seconds > 3600) throw std::invalid_argument("超时时间需在 0..3600 s");
                    if (rpm > psmp::Servo::kHardMaxRpm) throw std::out_of_range("定位速度超出 3000 rpm");
                    preparePosition(motor, acc, dec);
                    motor.refreshUnits();
                    uint32_t speedUU = motor.units().velocityFromRpm(rpm);
                    int timeout = int(seconds * 1000.0);
                    if (cmd == "abs") motor.moveAbsolute(motor.units().positionFromDegrees(deg), speedUU, timeout);
                    else motor.moveRelative(deg, speedUU, timeout);
                    int32_t pos = motor.positionRaw();
                    std::cout << "到位：位置 " << pos << " UU（输出轴 "
                              << fixed(motor.units().degreesFromPosition(pos), 2) << " deg）\n";
                    // 与速度模式同样的安全逻辑：到位即失能，让抱闸立刻抱住，不靠电流长时间锁轴
                    motor.disable();
                    std::cout << "已失能，抱闸闭合锁位（状态字 " << psmp::hex(motor.statusword(), 4) << "）。\n";
                } else if (cmd == "clr" || cmd == "reset" || cmd == "clear") {
                    std::cout << "清除报警 ...\n";
                    motor.resetFault();
                    std::cout << "故障位已清零，重新配置运行模式 ...\n";
                    motor.configure(3, acc, dec);
                    std::cout << "已重新配置 PV，保持失能（抱闸闭合）。直接输入 f/r 即可起步。\n";
                } else if (cmd == "mon" || cmd == "monitor") {
                    need(1, 1);
                    double ms = args[0];
                    if (ms <= 0 || ms > 600000) throw std::invalid_argument("监控时间需在 1..600000 ms");
                    const auto end = psmp::Clock::now() + std::chrono::milliseconds(int(ms));
                    std::cout << "时间(ms)  目标(rpm)  实际(rpm)   位置(UU)    状态字\n";
                    const auto start = psmp::Clock::now();
                    while (!gInterrupted && psmp::Clock::now() < end) {
                        uint16_t sw = motor.statusword();
                        int32_t pos = motor.positionRaw();
                        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                                           psmp::Clock::now() - start).count();
                        std::cout << std::setw(8) << elapsed << "  " << std::setw(9) << fixed(motor.targetRpm(), 1)
                                  << "  " << std::setw(9) << fixed(motor.motorRpm(), 2) << "  " << std::setw(10)
                                  << pos << "  " << psmp::hex(sw, 4) << '\n';
                        if (sw & 0x0008) {
                            std::cout << "！监控中出现故障，转入故障信息 ...\n";
                            printErrors(motor);
                            break;
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                } else if (cmd == "brake") {
                    auto duty = motor.sdo().readAny(0x2002, 0x04);
                    auto delay = motor.sdo().readAny(0x2002, 0x0A);
                    std::cout << "抱闸 PWM 占空比 2002h:04h = " << duty.value << " %"
                              << "（手册建议 ≥90；100 = 持续接通，不调 PWM）\n";
                    std::cout << "抱闸断电延时 2002h:0Ah = " << delay.value
                              << " ms（抱闸闭合后再断电机电流的等待时间）\n";
                    try {
                        auto gp = motor.sdo().readAny(0x200A, 0x1F);
                        auto tq = motor.sdo().readAny(0x200A, 0x20);
                        std::cout << "重力预设 200Ah:1Fh = " << gp.value << "（0=关闭，1=使能）、"
                                  << "预设转矩 200Ah:20h = " << tq.value << "（0.1% 额定）\n";
                        if (!gp.value || !tq.value)
                            std::cout << "  警告：重力预设未生效。垂直/高空负载在松闸瞬间会先下坠，"
                                         "手册 7.3 注 1 要求垂直轴开启（需 NiMStudio 设置负载转矩）。\n";
                    } catch (const std::exception&) {
                        std::cout << "重力预设 200Ah:1Fh/20h：读取失败（固件可能不支持该对象）\n";
                    }
                    if (duty.value && duty.value < 90)
                        std::cout << "  提示：占空比偏低时抱闸线圈电压不足，衔铁可能半吸合而持续嗡响并拖滞。\n";
                    if (delay.value < 100)
                        std::cout << "  警告：延时仅 " << delay.value
                                  << " ms，垂直/高空负载在停机瞬间可能先下沉再被抱住，建议设 300 以上。\n";
                    if (!rawArgs.empty()) {
                        if ((motor.statusword() & 0x006F) == 0x0027)
                            throw std::runtime_error("请先 dis 失能再改抱闸参数（停机生效）");
                        if (rawArgs[0] == "delay" || rawArgs[0] == "延时") {
                            if (rawArgs.size() != 2)
                                throw std::invalid_argument("用法：brake delay <ms>，例如 brake delay 400");
                            double ms = number(rawArgs[1]);
                            if (ms < 0 || ms > 65535 || std::floor(ms) != ms)
                                throw std::invalid_argument("延时必须是 0..65535 的整数毫秒");
                            motor.sdo().write<uint16_t>(0x2002, 0x0A, static_cast<uint16_t>(ms));
                            auto back = motor.sdo().readAny(0x2002, 0x0A);
                            std::cout << "抱闸断电延时已写入并回读：" << back.value << " ms"
                                      << "（停机生效：断电重启电机或重新 en 后生效）\n";
                            if (back.value < 300)
                                std::cout << "  ！实测：150 ms 时 sf 交接漂移 -0.26°，400 ms 时只有 -0.09°。"
                                             "延时越短，撤力时抱闸越没咬实，垂直轴建议 ≥300。\n";
                        } else {
                            double v = number(rawArgs[0]);
                            if (v < 1 || v > 100 || std::floor(v) != v)
                                throw std::invalid_argument("占空比必须是 1..100 的整数（延时用 brake delay <ms>）");
                            motor.sdo().write<uint16_t>(0x2002, 0x04, static_cast<uint16_t>(v));
                            auto back = motor.sdo().readAny(0x2002, 0x04);
                            std::cout << "占空比已写入并回读：" << back.value
                                      << " %（停机生效：需重新 en，或断电重启电机）\n";
                        }
                    }
                } else if (cmd == "grav" || cmd == "gravity") {
                    // 垂直轴重力预设：在线辨识 200Dh:0Bh → 结果 200Ah:20h → 启用 200Ah:1Fh
                    // 解决"松闸瞬间伺服还没建立转矩，负载先往下掉"这一拍
                    auto readSigned = [&](uint16_t idx, uint8_t sub, bool& ok) -> long long {
                        ok = false;
                        try {
                            auto v = motor.sdo().readAny(idx, sub);
                            ok = true;
                            if (v.size == 1) return static_cast<int8_t>(v.value & 0xFFu);
                            if (v.size == 2) return static_cast<int16_t>(v.value & 0xFFFFu);
                            return static_cast<int32_t>(v.value);
                        } catch (const std::exception&) {
                            return 0;
                        }
                    };
                    auto writeObj = [&](uint16_t idx, uint8_t sub, long long value) -> long long {
                        const unsigned size = motor.sdo().readAny(idx, sub).size;  // 先探测宽度再写
                        motor.sdo().writeAny(idx, sub, static_cast<uint32_t>(value), size);
                        auto back = motor.sdo().readAny(idx, sub);
                        if (back.size == 1) return static_cast<int8_t>(back.value & 0xFFu);
                        if (back.size == 2) return static_cast<int16_t>(back.value & 0xFFFFu);
                        return static_cast<int32_t>(back.value);
                    };
                    auto saveAll = [&]() -> bool {
                        std::cout << "  保存到 Flash（1010h:01h = 0x65766173）...\n";
                        motor.sdo().write<uint32_t>(0x1010, 0x01, 0x65766173u);
                        std::this_thread::sleep_for(std::chrono::milliseconds(300));
                        try {
                            return motor.sdo().read<uint32_t>(0x1010, 0x01) == 1;
                        } catch (const std::exception&) {
                            return false;
                        }
                    };

                    bool okGp = false, okTq = false, okId = false;
                    const long long gp = readSigned(0x200A, 0x1F, okGp);
                    const long long tq = readSigned(0x200A, 0x20, okTq);
                    const long long idState = readSigned(0x200D, 0x0B, okId);
                    const std::string mode = rawArgs.empty() ? "" : rawArgs[0];

                    if (mode.empty()) {
                        std::cout << "重力预设 200Ah:1Fh : "
                                  << (okGp ? (gp ? "1（已启用）" : "0（关闭）") : "读不到") << "\n";
                        std::cout << "预设转矩 200Ah:20h : " << (okTq ? std::to_string(tq) : "读不到")
                                  << (okTq ? "（单位 0.1% 额定；负值代表方向）" : "") << "\n";
                        std::cout << "辨识状态 200Dh:0Bh : " << (okId ? std::to_string(idState) : "读不到")
                                  << (okId ? (idState ? "（辨识进行中）" : "（空闲）") : "") << "\n";
                        if (!okGp || !okTq)
                            std::cout << "！固件读不到 200Ah:1Fh/20h，做不了重力预设，只能靠程序侧托住。\n";
                        else if (!gp || !tq)
                            std::cout << "→ 还没启用。装好负载、托住轴、使能零速后执行 grav on。\n";
                        else
                            std::cout << "→ 已启用。换负载 / 换减速机后必须重做 grav on。\n";
                        continue;
                    }

                    if (mode == "on" || mode == "auto") {
                        if (!okGp || !okTq || !okId)
                            throw std::runtime_error("驱动器读不到 200Ah:1Fh/20h 或 200Dh:0Bh，无法在线辨识");
                        const uint16_t sw = motor.statusword();
                        if (!psmp::operationEnabled(sw))
                            throw std::runtime_error("请先 en 使能并保持零速（松闸前务必用支架/吊具托住负载）");
                        bool okRpm = false;
                        const long long rpm = readSigned(0x606C, 0, okRpm);
                        if (!okRpm || (rpm < 0 ? -rpm : rpm) > 5)
                            throw std::runtime_error("轴还在转（606Ch = " + std::to_string(rpm) +
                                                     " rpm），先 stop 到静止再辨识");
                        bool okPosA = false;
                        const long long posBefore = readSigned(0x6064, 0, okPosA);
                        std::cout << "在线重力辨识（200Dh:0Bh = 1）：3 秒后开始，随时 Ctrl+C 中止。\n"
                                     "  轴必须由支架/吊具托住——辨识过程中抱闸可能松开。\n";
                        for (int i = 3; i >= 1; --i) {
                            std::cout << "  " << i << " ...\n" << std::flush;
                            std::this_thread::sleep_for(std::chrono::seconds(1));
                        }
                        writeObj(0x200D, 0x0B, 1);
                        std::cout << "  已写 1，等待驱动器完成 ...\n";
                        bool finished = false;
                        for (int waited = 0; waited < 15000; waited += 200) {
                            std::this_thread::sleep_for(std::chrono::milliseconds(200));
                            bool okNow = false;
                            if (readSigned(0x200D, 0x0B, okNow) == 0 && okNow) {
                                finished = true;
                                break;
                            }
                        }
                        if (!finished)
                            std::cout << "！15 s 内 200Dh:0Bh 没回到 0：辨识可能仍在做或已失败，"
                                         "稍后再执行 grav 看状态\n";
                        bool okTqNew = false;
                        const long long tqNew = readSigned(0x200A, 0x20, okTqNew);
                        bool okPosB = false;
                        const long long posAfter = readSigned(0x6064, 0, okPosB);
                        const double uppt = motor.units().unitsPerMotorTurn();
                        const double movedDeg =
                            (okPosA && okPosB && uppt > 0) ? double(posAfter - posBefore) / uppt * 360.0 : 0.0;
                        std::cout << "  辨识结果 200Ah:20h = " << tqNew << "（辨识前 " << tq
                                  << "），期间轴位移 " << fixed(movedDeg, 2) << "°\n";
                        if (!okTqNew || tqNew == 0) {
                            std::cout << "！结果仍是 0：多为条件不满足（负载没挂上 / 未零速 / 抱闸状态不对）。"
                                         "可试 dis 后重新 en 再 grav on，或用手动值 grav set <转矩>。\n";
                            continue;
                        }
                        writeObj(0x200A, 0x1F, 1);
                        std::cout << "  已写 200Ah:1Fh = 1（启用重力预设）\n";
                        if (!saveAll())
                            std::cout << "！保存未确认，请重试 save 或断电后核对\n";
                        std::cout << "→ 完成。断电重启电机后生效，之后用 f/r 起步看松闸瞬间的掉幅是否变小。\n";
                        continue;
                    }

                    if (mode == "off") {
                        writeObj(0x200A, 0x1F, 0);
                        std::cout << "已关闭重力预设（200Ah:1Fh = 0），预设值保留\n";
                        if (!saveAll())
                            std::cout << "！保存未确认，请重试或者断电后核对\n";
                        std::cout << "断电重启后生效。\n";
                        continue;
                    }

                    if (mode == "set") {
                        if (rawArgs.size() != 2)
                            throw std::invalid_argument("用法：grav set <值>，单位 0.1% 额定，例如 grav set 300");
                        const double v = number(rawArgs[1]);
                        if (std::floor(v) != v || v < -30000 || v > 30000)
                            throw std::invalid_argument("预设转矩必须是 -30000..30000 的整数（0.1% 额定）");
                        writeObj(0x200A, 0x20, static_cast<long long>(v));
                        writeObj(0x200A, 0x1F, 1);
                        std::cout << "已写 200Ah:20h = " << v << "、200Ah:1Fh = 1（手动值）\n";
                        if (!saveAll())
                            std::cout << "！保存未确认，请重试或者断电后核对\n";
                        std::cout << "断电重启后生效。\n";
                        continue;
                    }

                    throw std::invalid_argument(
                        "用法：grav（看状态）/ grav on（辨识并启用）/ grav off（关闭）/ grav set <转矩>");
                } else if (cmd == "rd" || cmd == "read") {
                    if (rawArgs.empty() || rawArgs.size() > 2)
                        throw std::invalid_argument("用法：rd <索引> [子索引]，十六进制，例如 rd 2002 04");
                    auto parseHex = [](std::string s) {
                        if (!s.empty() && (s.back() == 'h' || s.back() == 'H')) s.pop_back();
                        if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) s = s.substr(2);
                        if (s.empty()) throw std::invalid_argument("十六进制数为空");
                        size_t used = 0;
                        unsigned long v = std::stoul(s, &used, 16);
                        if (used != s.size()) throw std::invalid_argument("不是合法的十六进制数：" + s);
                        return static_cast<unsigned>(v);
                    };
                    unsigned idx = parseHex(rawArgs[0]);
                    unsigned sub = rawArgs.size() == 2 ? parseHex(rawArgs[1]) : 0;
                    if (idx > 0xFFFF) throw std::invalid_argument("索引需在 0000..FFFF 之间");
                    if (sub > 0xFF) throw std::invalid_argument("子索引需在 00..FF 之间");
                    auto v = motor.sdo().readAny(static_cast<uint16_t>(idx), static_cast<uint8_t>(sub));
                    std::cout << psmp::hex(idx, 4) << ":" << psmp::hex(sub, 2) << " = " << v.value
                              << "（" << psmp::hex(v.value, static_cast<int>(v.size) * 2) << "，"
                              << v.size << " 字节）";
                    if (v.size == 2) std::cout << "，有符号 " << static_cast<int16_t>(v.value & 0xFFFFu);
                    else if (v.size == 4) std::cout << "，有符号 " << static_cast<int32_t>(v.value);
                    std::cout << '\n';
                } else if (cmd == "dbg") {
                    psmp::debugRaw() = !psmp::debugRaw();
                    std::cout << "原始报文显示：" << (psmp::debugRaw() ? "开" : "关") << '\n';
                } else if (cmd == "detail") {
                    gDetail = !gDetail;
                    std::cout << "sf 详细诊断输出：" << (gDetail ? "开" : "关") << '\n';
                } else if (cmd == "tune") {
                    // 一键写入本机实测得出的全部调优参数，并保存到 Flash。
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027) throw std::runtime_error("请先 stop 失能，再执行 tune");
                    if (sw & 0x0008) throw std::runtime_error("驱动器故障中，请先 err 查看并 clr 复位");
                    motor.refreshUnits();
                    acc = 10000.0;
                    dec = 3000.0;
                    fastDec = 6000.0;
                    struct Item {
                        const char* name;
                        bool ok;
                    };
                    std::vector<Item> items;
                    auto put16 = [&](uint16_t idx, uint8_t sub, uint16_t v, const char* name) {
                        bool ok = true;
                        try {
                            motor.sdo().write<uint16_t>(idx, sub, v);
                            ok = motor.sdo().readAny(idx, sub).value == v;
                        } catch (const std::exception&) {
                            ok = false;
                        }
                        items.push_back({name, ok});
                    };
                    auto put32 = [&](uint16_t idx, uint8_t sub, uint32_t v, const char* name) {
                        bool ok = true;
                        try {
                            motor.sdo().write<uint32_t>(idx, sub, v);
                            ok = motor.sdo().readAny(idx, sub).value == v;
                        } catch (const std::exception&) {
                            ok = false;
                        }
                        items.push_back({name, ok});
                    };
                    const uint32_t accUu = motor.units().accelFromRpmPerSec(acc);
                    const uint32_t decUu = motor.units().accelFromRpmPerSec(dec);
                    const uint32_t fdecUu = motor.units().accelFromRpmPerSec(fastDec);
                    // 60C5h/60C6h 是加减速度上限，出厂 229 rpm/s 会把 6083/6084 削平；
                    // 但这两个值有的固件出厂就是 2147483647，只能"只升不降"。
                    auto raise32 = [&](uint16_t idx, uint32_t need, const char* name) {
                        bool ok = true;
                        try {
                            uint32_t cur = 0;
                            try {
                                cur = motor.sdo().readAny(idx, 0).value;
                            } catch (const std::exception&) {
                            }
                            if (cur >= need) {
                                items.push_back({name, true});
                                return;
                            }
                            motor.sdo().write<uint32_t>(idx, 0, need);
                            ok = motor.sdo().readAny(idx, 0).value >= need;
                        } catch (const std::exception&) {
                            ok = false;
                        }
                        items.push_back({name, ok});
                    };
                    raise32(0x60C5, accUu, "60C5h 加速度上限");
                    raise32(0x60C6, fdecUu, "60C6h 减速度上限");
                    put32(0x6083, 0, accUu, "6083h 加速度 10000 rpm/s");
                    put32(0x6084, 0, decUu, "6084h 减速度 3000 rpm/s");
                    put32(0x6085, 0, fdecUu, "6085h 快停 6000 rpm/s");
                    put16(0x6086, 0, 0, "6086h 梯形曲线");
                    put16(0x2002, 0x04, 100, "2002h:04h 抱闸 PWM 100%");
                    put16(0x2002, 0x0A, 400, "2002h:0Ah 抱闸延时 400ms");
                    put16(0x2004, 0x05, 30, "2004h:05h 自动抱闸");
                    std::cout << "已写入调优参数：\n";
                    for (const auto& it : items)
                        std::cout << "  " << (it.ok ? "OK   " : "失败 ") << it.name << '\n';
                    std::cout << "保存到 Flash ...\n";
                    motor.sdo().write<uint32_t>(0x1010, 0x01, 0x65766173u);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                    bool saved = false;
                    try {
                        saved = motor.sdo().readAny(0x1010, 0x01).value == 1;
                    } catch (const std::exception&) {
                    }
                    std::cout << (saved ? "已保存（1010h:01h 回读 1）。可直接 f / r / sf。"
                                        : "保存命令已发出，但 1010h:01h 回读异常，请再执行一次 save。")
                              << '\n';
                } else if (cmd == "save") {
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027)
                        throw std::runtime_error(
                            "请先 dis 失能再保存：手册规定使能状态下写 1010h 会报“不能执行命令”故障");
                    if (sw & 0x0008)
                        throw std::runtime_error("驱动器故障中，请先 err 查看原因并 clr 复位后再保存");
                    std::cout << "写入保存命令 1010h:01h = 0x65766173 ...\n";
                    motor.sdo().write<uint32_t>(0x1010, 0x01, 0x65766173u);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                    bool readOk = true;
                    uint32_t ret = 0;
                    try {
                        ret = motor.sdo().read<uint32_t>(0x1010, 0x01);
                    } catch (const std::exception&) {
                        readOk = false;
                    }
                    if (!readOk)
                        std::cout << "保存命令已发出，但回读 1010h:01h 失败；请断电重启后核对参数。\n";
                    else if (ret == 1)
                        std::cout << "保存成功（1010h:01h 回读 1）。\n";
                    else
                        std::cout << "保存返回 " << ret
                                  << "（≠1 表示未成功：确认已失能、母线电压不低于额定 80%）。\n";
                    if (motor.statusword() & 0x0008)
                        std::cout << "！保存后出现故障位，请 err 查看（注意 0x5544/0x5545 存储异常）。\n";
                    try {
                        auto d4 = motor.sdo().readAny(0x2002, 0x04);
                        auto dA = motor.sdo().readAny(0x2002, 0x0A);
                        std::cout << "已保存的值：2002h:04h = " << d4.value << " %，2002h:0Ah = "
                                  << dA.value << " ms。断电重启后仍有效。\n";
                    } catch (const std::exception&) {
                    }
                } else if (cmd == "id") {
                    need(1, 1);
                    double v = args[0];
                    if (v < 1 || v > 127 || std::floor(v) != v)
                        throw std::invalid_argument("节点号必须是 1..127 的整数");
                    uint16_t sw = motor.statusword();
                    if ((sw & 0x006F) == 0x0027) throw std::runtime_error("请先 dis 失能再修改节点号");
                    if (sw & 0x0008)
                        throw std::runtime_error("驱动器故障中，请先 err 查看并 clr 复位后再修改节点号");
                    const unsigned want = static_cast<unsigned>(v);
                    unsigned old = 0;
                    bool haveOld = false;
                    try {
                        old = motor.sdo().readAny(0x200C, 0x02).value;
                        haveOld = true;
                    } catch (const std::exception&) {
                    }
                    if (haveOld && old == want) {
                        std::cout << "节点号已经是 " << want << "，无需修改（未写 Flash）。\n";
                        continue;
                    }
                    std::cout << (haveOld ? "节点号 " + std::to_string(old) + " → " : "节点号 → ") << want
                              << "（写 200Ch:02h）...\n";
                    motor.sdo().write<uint16_t>(0x200C, 0x02, static_cast<uint16_t>(want));
                    const unsigned back = motor.sdo().readAny(0x200C, 0x02).value;
                    if (back != want)
                        throw std::runtime_error("节点号回读不一致（写入 " + std::to_string(want) + "，回读 " +
                                                 std::to_string(back) + "）；未保存，驱动器参数保持不变");
                    std::cout << "  已写入，回读确认 = " << back << "\n";
                    std::cout << "保存到 Flash（1010h:01h = 0x65766173）...\n";
                    motor.sdo().write<uint32_t>(0x1010, 0x01, 0x65766173u);
                    std::this_thread::sleep_for(std::chrono::milliseconds(300));
                    bool saved = false;
                    uint32_t ret = 0;
                    try {
                        ret = motor.sdo().read<uint32_t>(0x1010, 0x01);
                        saved = (ret == 1);
                    } catch (const std::exception&) {
                    }
                    if (saved)
                        std::cout << "  保存成功（1010h:01h 回读 1）。\n";
                    else
                        std::cout << "！保存未确认（1010h:01h 回读 " << ret << "）：断电重启后先用 st 看节点号，若仍是 "
                                  << old << " 再执行一次 id " << want << "\n";
                    std::cout << "节点号要断电重启才生效（600h/580h 收发 COB-ID 由节点号决定）。\n"
                                 "重启后这样连接：./psmp6040 "
                              << iface << " " << want << "\n本程序退出。\n";
                    break;
                } else {
                    std::cout << "未知命令：" << cmd << "，输入 h 查看帮助\n";
                }
            } catch (const std::invalid_argument& e) {
                std::cout << "输入错误：" << e.what() << '\n';
                printFaultBrief(motor);  // 若此时驱动器正好有故障，一并说出来
            } catch (const std::out_of_range& e) {
                std::cout << "超出范围：" << e.what() << '\n';
                printFaultBrief(motor);
            } catch (const psmp::SdoAbort& e) {
                std::cout << "对象访问被拒绝：" << e.what()
                          << "\n  可能是该固件没有此对象、对象只读，或参数不被接受。\n";
                printFaultBrief(motor);
                // 只有运动类命令出错才兜底停车——单纯读错对象不该把正在转的电机停掉
                const bool motionCmd =
                    (cmd == "f" || cmd == "r" || cmd == "v" || cmd == "run" || cmd == "abs" || cmd == "rel" ||
                     cmd == "stop" || cmd == "sf" || cmd == "stopfast" || cmd == "pv" || cmd == "vm" || cmd == "pp");
                if (motionCmd) brakeOnFailure(motor);
            } catch (const psmp::LinkError& e) {
                std::cout << "通信失败：" << e.what() << '\n';
                std::cout << "  请检查接线、波特率、终端电阻与节点号后重试。\n";
                brakeOnFailure(motor);
            } catch (const std::exception& e) {
                std::cout << "！执行失败：" << e.what() << '\n';
                printFaultBrief(motor);
                brakeOnFailure(motor);
            }
        }

        std::cout << "\n退出：停机并失能 ...\n";
        motor.shutdownNoThrow();
        return gInterrupted ? 130 : 0;
    } catch (const std::exception& e) {
        std::cerr << "启动失败：" << e.what() << '\n';
        std::cerr << "请确认 can0 已 up：sudo ip link set can0 up type can bitrate 1000000\n";
        return 1;
    }
}
