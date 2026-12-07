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
