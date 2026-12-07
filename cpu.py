# 读入 .yo 机器码，在 SEQ 模型下逐条执行，输出每步的状态快照。
import sys
import json
import struct

# STAT 的数值与评测用的 JSON 一致。
AOK, HLT, ADR, INS = 1, 2, 3, 4

# 0xf 表示没有寄存器，不是第 16 个通用寄存器。
RAX, RCX, RDX, RBX, RSP, RBP, RSI, RDI = 0, 1, 2, 3, 4, 5, 6, 7
R8, R9, R10, R11, R12, R13, R14, RNONE = 8, 9, 10, 11, 12, 13, 14, 15

# 首字节的高四位。条件传送、条件跳转和算术逻辑指令各自共用一个 icode。
I_HALT, I_NOP, I_RRMOVQ, I_IRMOVQ = 0, 1, 2, 3
I_RMMOVQ, I_MRMOVQ, I_ALU, I_JMP = 4, 5, 6, 7
I_CALL, I_RET, I_PUSHQ, I_POPQ = 8, 9, 10, 11


class Y86Simulator:
    def __init__(self, mem_size=8192):
        self.REG_NAMES = {
            0: "rax", 1: "rcx", 2: "rdx", 3: "rbx", 4: "rsp", 5: "rbp", 6: "rsi", 7: "rdi",
            8: "r8", 9: "r9", 10: "r10", 11: "r11", 12: "r12", 13: "r13", 14: "r14"
        }
        self.mem_size = mem_size
        # 指令和数据共用内存，地址按字节编号。
        self.memory = bytearray(mem_size)
        self.PC = 0
        self.STAT = AOK

        self.REG = {i: 0 for i in range(15)}
        self.REG[RNONE] = 0

        # ZF：结果为零；SF：结果的符号位；OF：有符号运算溢出。
        self.CC = {"ZF": 1, "SF": 0, "OF": 0}

        # 当前指令的中间量，不属于输出快照。
        # rA/rB 是编码里的寄存器号；valA/valB 是译码实际读出的值。
        # valC 是指令自带的常数，valP 是顺序地址（不是跳转后的 PC）。
        # valE 可能是运算结果、访存地址或新栈顶；valM 是从内存读回的值。
        self.icode = I_NOP
        self.ifun = 0
        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0
        self.valP = 0
        self.valA = 0
        self.valB = 0
        self.valE = 0
        self.valM = 0
        self.Cnd = False

        self.trace = []

    # 64 位补码与字节读写
    def to_signed64(self, val):
        """将无符号 64 位整数截断并转换为有符号补码整数"""
        val = val & 0xFFFFFFFFFFFFFFFF
        if val & 0x8000000000000000:
            val -= 0x10000000000000000
        return val

    def sign_extend(self, val, bits=64):
        """将指定位数的无符号整数转换为补码有符号整数"""
        # 低位照常计权，最高位的权重取负。
        sign_bit = 1 << (bits - 1)
        return (val & (sign_bit - 1)) - (val & sign_bit)

    def uint64(self, val):
        """将数值截断为 64 位无符号整数"""
        # Python 不会在 64 位处自动回绕。
        return val & 0xFFFFFFFFFFFFFFFF

    def read_mem(self, addr, size):
        """从指定内存地址读取指定字节数的数据，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return 0
        # addr + size 是开区间右端，等于 mem_size 时仍然合法。
        data = self.memory[addr : addr + size]
        if size == 1:
            return data[0]
        elif size == 8:
            # <Q：小端序、无符号 64 位。先保留位模式，需要时再解释符号。
            return struct.unpack('<Q', data)[0]
        return 0

    def write_mem(self, addr, size, val):
        """将数据写入指定的内存地址，若地址越界则触发 ADR 异常"""
        if addr < 0 or addr + size > self.mem_size:
            self.STAT = ADR
            return
        if size == 8:
            self.memory[addr : addr + size] = struct.pack('<Q', self.uint64(val))

    def check_cond(self, ifun):
        """根据当前条件码寄存器，判断跳转或条件传送是否满足"""
        zf, sf, of = self.CC["ZF"], self.CC["SF"], self.CC["OF"]
        # 跳转和条件传送共用 ifun 的定义：
        # 0 无条件，1 <=，2 <，3 ==，4 !=，5 >=，6 >。
        # 有符号比较要看 SF ^ OF。发生溢出时，仅看 SF 会把大小关系判反。
        if ifun == 0: return True
        if ifun == 1: return (sf ^ of) | zf
        if ifun == 2: return sf ^ of
        if ifun == 3: return zf
        if ifun == 4: return not zf
        if ifun == 5: return not (sf ^ of)
        if ifun == 6: return not (sf ^ of) and not zf
        return False

    # SEQ 的六个阶段。处理完一条指令后才开始下一条。

    def fetch(self):
        """取指阶段 (Fetch)"""
        if self.PC < 0 or self.PC >= self.mem_size:
            self.STAT = ADR
            return

        byte0 = self.read_mem(self.PC, 1)
        if self.STAT != AOK:
            return

        # 例如 0x61：高四位 6 是 OPq，低四位 1 是 subq。
        self.icode = byte0 >> 4
        self.ifun = byte0 & 0x0F

        # 先检查编码再处理 halt；例如 0x01 不是合法的停机指令。
        if self.icode < I_HALT or self.icode > I_POPQ:
            self.STAT = INS
            return

        if self.icode in (I_RRMOVQ, I_JMP):
            if self.ifun > 6:
                self.STAT = INS
                return
        elif self.icode == I_ALU:
            if self.ifun > 3:
                self.STAT = INS
                return
        else:
            if self.ifun != 0:
                self.STAT = INS
                return

        if self.icode == I_HALT:
            self.STAT = HLT
            return

        # 首字节之后可能跟一个寄存器字节、八字节常数，或两者都有。
        need_reg = self.icode in (I_RRMOVQ, I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_ALU, I_PUSHQ, I_POPQ)
        need_valC = self.icode in (I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_JMP, I_CALL)

        self.rA = RNONE
        self.rB = RNONE
        self.valC = 0
        offset = self.PC + 1

        if need_reg:
            reg_byte = self.read_mem(offset, 1)
            if self.STAT != AOK:
                return
            self.rA = reg_byte >> 4
            self.rB = reg_byte & 0x0F
            offset += 1

        if need_valC:
            self.valC = self.read_mem(offset, 8)
            if self.STAT != AOK:
                return
            offset += 8

        # offset 已越过本条指令的最后一个字节。
        self.valP = offset

    def decode(self):
        """译码阶段 (Decode)"""
        srcA = RNONE
        srcB = RNONE

        # pop/ret 从旧栈顶读数据，即使指令中没有显式写出 %rsp。
        if self.icode in (I_RRMOVQ, I_RMMOVQ, I_ALU, I_PUSHQ):
            srcA = self.rA
        elif self.icode in (I_POPQ, I_RET):
            srcA = RSP

        # 栈指令还要用旧 %rsp 计算新栈顶。pop/ret 会把它同时送到 A、B。
        if self.icode in (I_RMMOVQ, I_MRMOVQ, I_ALU):
            srcB = self.rB
        elif self.icode in (I_PUSHQ, I_POPQ, I_CALL, I_RET):
            srcB = RSP

        # 在写回前读数，所以 pushq %rsp 压入的是减 8 前的 %rsp。
        self.valA = self.REG[srcA] if srcA != RNONE else 0
        self.valB = self.REG[srcB] if srcB != RNONE else 0

    def execute(self):
        """执行阶段 (Execute)"""
        self.valE = 0
        self.Cnd = False

        aluA = 0
        aluB = 0

        # 加法通路也用来做传送（加 0）、算有效地址（基址加偏移）
        # 和更新栈顶（旧 %rsp 加减 8）。
        if self.icode in (I_RRMOVQ, I_ALU):
            aluA = self.valA
        elif self.icode in (I_IRMOVQ, I_RMMOVQ, I_MRMOVQ):
            aluA = self.valC
        elif self.icode in (I_CALL, I_PUSHQ):
            aluA = -8
        elif self.icode in (I_RET, I_POPQ):
            aluA = 8

        if self.icode in (I_RMMOVQ, I_MRMOVQ, I_ALU, I_CALL, I_PUSHQ, I_RET, I_POPQ):
            aluB = self.valB
        elif self.icode in (I_RRMOVQ, I_IRMOVQ):
            aluB = 0

        # CC 只随 OPq 更新。传送、地址计算和栈操作不改 CC。
        if self.icode == I_ALU:
            a = self.sign_extend(aluA)
            b = self.sign_extend(aluB)
            of = 0

            # 同号相加，截成 64 位后变号，才算有符号溢出。
            if self.ifun == 0:  # addq
                res = self.uint64(b + a)
                res_s = self.sign_extend(res)
                if ((a < 0) == (b < 0)) and ((res_s < 0) != (a < 0)):
                    of = 1
            # 异号相减时，结果若与被减数 B 异号，说明发生溢出。
            elif self.ifun == 1:  # subq (valB - valA)
                res = self.uint64(b - a)
                res_s = self.sign_extend(res)
                if ((b < 0) != (a < 0)) and ((res_s < 0) != (b < 0)):
                    of = 1
            elif self.ifun == 2:  # andq
                res = self.uint64(aluB & aluA)
                res_s = self.sign_extend(res)
            elif self.ifun == 3:  # xorq
                res = self.uint64(aluB ^ aluA)
                res_s = self.sign_extend(res)
            else:
                res = 0
                res_s = 0

            self.valE = res
            self.CC["ZF"] = 1 if res == 0 else 0
            self.CC["SF"] = 1 if res_s < 0 else 0
            self.CC["OF"] = of
        elif self.icode in (I_RRMOVQ, I_IRMOVQ, I_RMMOVQ, I_MRMOVQ, I_CALL, I_PUSHQ, I_RET, I_POPQ):
            self.valE = self.uint64(aluB + aluA)

        # 此处只算条件；是否写寄存器或改 PC，由后面各阶段决定。
        if self.icode in (I_RRMOVQ, I_JMP):
            self.Cnd = bool(self.check_cond(self.ifun))

    def memory_stage(self):
        """访存阶段 (Memory)"""
        self.valM = 0

        # 压栈先减栈指针再写；弹栈用旧栈顶读，新栈顶留给写回。
        addr = 0
        if self.icode in (I_RMMOVQ, I_PUSHQ, I_CALL, I_MRMOVQ):
            addr = self.valE
        elif self.icode in (I_POPQ, I_RET):
            addr = self.valA

        if self.icode in (I_RMMOVQ, I_PUSHQ):
            self.write_mem(addr, 8, self.valA)
        elif self.icode == I_CALL:
            # call 压的是顺序地址（返回点），不是函数入口 valC。
            self.write_mem(addr, 8, self.valP)

        if self.icode in (I_MRMOVQ, I_POPQ, I_RET):
            self.valM = self.read_mem(addr, 8)

    def write_back(self):
        """写回阶段 (Write Back)"""
        # 课程模板在访存 ADR 后仍进入写回，随后才停止，不在这里提前返回。

        dstE = RNONE
        dstM = RNONE

        # 条件传送不成立时不分配写回目标。栈指针从执行通路写回。
        if self.icode == I_RRMOVQ:
            dstE = self.rB if self.Cnd else RNONE
        elif self.icode in (I_IRMOVQ, I_ALU):
            dstE = self.rB
        elif self.icode in (I_PUSHQ, I_POPQ, I_CALL, I_RET):
            dstE = RSP

        # ret 的 valM 是返回地址，送往 PC，不写通用寄存器。
        if self.icode in (I_MRMOVQ, I_POPQ):
            dstM = self.rA

        # popq %rsp 的两个目标都是 %rsp。先写 valE，才能让弹出的 valM 覆盖它。
        if dstE != RNONE:
            self.REG[dstE] = self.valE
        if dstM != RNONE:
            self.REG[dstM] = self.valM

    def update_pc(self):
        """更新 PC 阶段 (Update PC)"""
        # valC 来自指令，valM 来自栈，valP 是顺序地址。
        if self.icode == I_CALL:
            self.PC = self.valC
        elif self.icode == I_JMP and self.Cnd:
            self.PC = self.valC
        elif self.icode == I_RET:
            self.PC = self.valM
        else:
            self.PC = self.valP

    # 与评测脚本约定的快照格式
    def dump_state(self):
        """将当前状态转存为字典"""
        mem_dump = {}
        # 输出按 8 字节一组，只留非零项。机器的实际访存仍然按字节寻址。
        for addr in range(0, self.mem_size, 8):
            val = struct.unpack('<q', self.memory[addr:addr+8])[0]
            if val != 0:
                mem_dump[str(addr)] = val

        state = {
            # 复制条件码，否则后续指令会改到早先的快照。
            "CC": dict(self.CC),
            "MEM": mem_dump,
            "PC": self.PC,
            "REG": {self.REG_NAMES[k]: self.to_signed64(v) for k, v in sorted(self.REG.items()) if k != RNONE},
            "STAT": self.STAT
        }
        self.trace.append(state)

    # 程序装载与主循环
    def load_program(self, file_obj):
        """解析器 Parser"""
        for line in file_obj:
            # 竖线后面是供人阅读的汇编列表，不参与执行。
            idx = line.find('|')
            code_part = line[:idx].strip() if idx != -1 else line.strip()
            if not code_part:
                continue
            if ':' in code_part:
                addr_str, data_str = code_part.split(':', 1)
                addr_str, data_str = addr_str.strip(), data_str.strip()
                if addr_str and data_str:
                    addr = int(addr_str, 16)
                    data_bytes = bytes.fromhex(data_str)
                    for i, b in enumerate(data_bytes):
                        if addr + i < len(self.memory):
                            self.memory[addr + i] = b

    def run(self):
        """主循环：时钟步进"""
        while self.STAT == AOK:
            # 取到 halt 或取指出错时，不再执行后面的阶段。
            self.fetch()
            if self.STAT != AOK:
                self.dump_state()
                break

            self.decode()
            self.execute()
            self.memory_stage()

            # 评测用例 prog10 按模板要求检查：访存出错仍写回，但不更新 PC。
            self.write_back()

            if self.STAT != AOK:
                self.dump_state()
                break

            # 正常快照中的 PC 已经指向下一条；停机快照保留出错或 halt 的地址。
            self.update_pc()
            self.dump_state()

        print(json.dumps(self.trace, indent=4))


if __name__ == "__main__":
    sim = Y86Simulator()
    sim.load_program(sys.stdin)
    sim.run()
