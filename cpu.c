#include "cpu_common.h"

/*
 * Y86-64 顺序执行（SEQ）处理器的六个阶段。
 * 每个阶段通过 CPU 结构体中的暂存值传递数据：
 *   icode/ifun/rA/rB/valC/valP  —— 取指阶段从指令字节中解析出的字段
 *   valA/valB                   —— 译码阶段从寄存器堆读出的操作数
 *   valE                        —— 执行阶段 ALU 的计算结果
 *   valM                        —— 访存阶段从内存读出的数据
 *   cnd                         —— 条件码判定结果（供 cmovXX / jXX 使用）
 * 参考：CSAPP 第 4 章 4.3 节（SEQ 的硬件实现）。
 */

/* 该指令是否带寄存器指示字节（rA:rB 各占 4 位） */
static int need_regids(int icode)
{
    return icode == I_RRMOVQ || icode == I_IRMOVQ ||
           icode == I_RMMOVQ || icode == I_MRMOVQ ||
           icode == I_ALU    || icode == I_PUSHQ  || icode == I_POPQ;
}

/* 该指令是否带 8 字节立即数 valC（偏移量 / 跳转目标 / 立即数） */
static int need_valC(int icode)
{
    return icode == I_IRMOVQ || icode == I_RMMOVQ || icode == I_MRMOVQ ||
           icode == I_JMP   || icode == I_CALL;
}

/* 读寄存器：RNONE（编码 0xF，表示“无寄存器”）约定读出 0 */
static uint64_t reg_read(const CPU *cpu, int id)
{
    return id == RNONE ? 0 : cpu->reg[id];
}

/* 写寄存器：目标为 RNONE 时静默丢弃（例如条件不成立的 cmovXX） */
static void reg_write(CPU *cpu, int id, uint64_t value)
{
    if (id != RNONE)
        cpu->reg[id] = value;
}

void fetch(CPU *cpu)
{
    uint64_t byte0 = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;          /* PC 越界：read_mem 已置 ADR */
    cpu->icode = (int)(byte0 >> 4);        /* 高 4 位：指令代码 */
    cpu->ifun  = (int)(byte0 & 15);        /* 低 4 位：功能代码 */

    int ic = cpu->icode, fn = cpu->ifun;

    /* 校验指令编码：非法 icode（如 0xFF）或非法 ifun 一律 INS 停机 */
    if (ic > I_POPQ ||
        ((ic == I_RRMOVQ || ic == I_JMP) && fn > 6) ||
        (ic == I_ALU && fn > 3) ||
        ((ic == I_HALT || ic == I_NOP) && fn != 0)) {
        cpu->stat = INS;
        return;
    }

    /* 依次读出寄存器字节和立即数，valP = 下一条指令的地址 */
    cpu->rA = cpu->rB = RNONE;
    cpu->valC = 0;
    uint64_t p = cpu->pc + 1;
    if (need_regids(ic)) {
        uint64_t regs = read_mem(cpu, p, 1);
        if (cpu->stat != AOK) return;      /* 指令被内存边界截断：ADR */
        cpu->rA = (int)(regs >> 4);
        cpu->rB = (int)(regs & 15);
        p += 1;
        /* 校验寄存器编码：该出现真实寄存器的位置不能是 0xF，
           该填 0xF 的位置（irmovq 的 rA、pushq/popq 的 rB）不能是真实寄存器 */
        int bad = 0;
        switch (ic) {
        case I_RRMOVQ: case I_ALU:
            bad = cpu->rA == RNONE || cpu->rB == RNONE; break;
        case I_IRMOVQ:
            bad = cpu->rA != RNONE || cpu->rB == RNONE; break;
        case I_RMMOVQ: case I_MRMOVQ:
            bad = cpu->rA == RNONE; break;   /* rB 可为 RNONE，表示无基址 */
        case I_PUSHQ: case I_POPQ:
            bad = cpu->rA == RNONE || cpu->rB != RNONE; break;
        }
        if (bad) { cpu->stat = INS; return; }
    }
    if (need_valC(ic)) {
        cpu->valC = read_mem(cpu, p, 8);   /* 小端序读 8 字节 */
        if (cpu->stat != AOK) return;
        p += 8;
    }
    cpu->valP = p;

    if (ic == I_HALT) {                    /* halt：置 HLT，PC 停在原地 */
        cpu->stat = HLT;
        return;
    }
}

void decode(CPU *cpu)
{
    /* 译码 = 从寄存器堆读操作数。srcA/srcB 的选择对应硬件上的两个读端口。
       栈指令隐式使用 %rsp：pushq/call 读它做递减，popq/ret 读它做递增，
       且 popq/ret 还要用 %rsp 作为访存地址（所以 srcA 也是 RSP）。 */
    int srcA = RNONE, srcB = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ: case I_RMMOVQ: case I_ALU: case I_PUSHQ:
        srcA = cpu->rA; break;
    case I_POPQ: case I_RET:
        srcA = RSP; break;
    }
    switch (cpu->icode) {
    case I_ALU: case I_RMMOVQ: case I_MRMOVQ:
        srcB = cpu->rB; break;
    case I_PUSHQ: case I_POPQ: case I_CALL: case I_RET:
        srcB = RSP; break;
    }
    cpu->valA = reg_read(cpu, srcA);
    cpu->valB = reg_read(cpu, srcB);
}

void execute(CPU *cpu)
{
    /* 执行 = ALU 运算。全程用 uint64_t 无符号运算，自然实现 64 位回绕。
       ALU 只有两个输入端，不同指令复用：
         OPq            : valA, valB 做四则/逻辑运算，并更新条件码
         irmovq/rmmovq/mrmovq : valC + valB（算立即数或有效地址）
         pushq/call     : valB - 8（栈向低地址生长）
         popq/ret       : valB + 8
         cmovXX/jXX     : 不做运算，只用 check_cond 算出 cnd */
    cpu->valE = 0;
    cpu->cnd = 0;
    uint64_t a = cpu->valA, b = cpu->valB;
    switch (cpu->icode) {
    case I_ALU: {
        uint64_t r = 0;
        int of = 0;
        switch (cpu->ifun) {
        case 0: /* addq: r = a + b，同号相加结果变号则溢出 */
            r = a + b;
            of = (int)((~(a ^ b) & (a ^ r)) >> 63);
            break;
        case 1: /* subq: r = b - a（注意 Y86 是 目的 -= 源），异号相减结果变号则溢出 */
            r = b - a;
            of = (int)(((a ^ b) & (b ^ r)) >> 63);
            break;
        case 2: /* andq */
            r = a & b;
            break;
        case 3: /* xorq */
            r = a ^ b;
            break;
        }
        cpu->valE = r;
        cpu->zf = (r == 0);
        cpu->sf = (int)(r >> 63);
        cpu->of = of;
        break;
    }
    case I_IRMOVQ: case I_RMMOVQ: case I_MRMOVQ:
        cpu->valE = b + cpu->valC;
        break;
    case I_PUSHQ: case I_CALL:
        cpu->valE = b - 8;
        break;
    case I_POPQ: case I_RET:
        cpu->valE = b + 8;
        break;
    case I_RRMOVQ:
        /* rrmovq/cmovXX：ALU 直通 valA（相当于 0 + valA），写回时由 cnd 决定是否写入 */
        cpu->valE = a;
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    case I_JMP:
        cpu->cnd = check_cond(cpu, cpu->ifun);
        break;
    }
}

void memory_stage(CPU *cpu)
{
    /* 访存 = 数据内存的唯一读写口。
       读：mrmovq 用 valE（有效地址）；popq/ret 用 valA（旧 %rsp）。
       写：rmmovq/pushq 写 valA；call 写 valP（返回地址 = call 的下一条指令）。
       越界由 read_mem/write_mem 统一置 ADR：非法读返回 0，非法写被拦截。 */
    cpu->valM = 0;
    switch (cpu->icode) {
    case I_MRMOVQ:
        cpu->valM = read_mem(cpu, cpu->valE, 8);
        break;
    case I_POPQ: case I_RET:
        cpu->valM = read_mem(cpu, cpu->valA, 8);
        break;
    case I_RMMOVQ: case I_PUSHQ:
        write_mem(cpu, cpu->valE, 8, cpu->valA);
        break;
    case I_CALL:
        write_mem(cpu, cpu->valE, 8, cpu->valP);
        break;
    }
}

void write_back(CPU *cpu)
{
    /* 写回 = 寄存器堆的两个写端口：
       dstE 写 ALU 结果 valE，dstM 写内存结果 valM。
       注意：即使访存阶段触发了 ADR，本阶段仍会执行（主循环保证），
       这样 pushq 越界时 %rsp 的递减依然生效（见 prog10 测试）。
       cmovXX 条件不成立时 dstE = RNONE，等价于 nop。 */
    int dstE = RNONE, dstM = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ:                      /* rrmovq / cmovXX */
        dstE = cpu->cnd ? cpu->rB : RNONE;
        break;
    case I_IRMOVQ: case I_ALU:
        dstE = cpu->rB;
        break;
    case I_PUSHQ: case I_POPQ: case I_CALL: case I_RET:
        dstE = RSP;
        break;
    }
    switch (cpu->icode) {
    case I_MRMOVQ: case I_POPQ:
        dstM = cpu->rA;
        break;
    }
    reg_write(cpu, dstE, cpu->valE);
    /* 先写 valE 再写 valM：popq %rsp 时两个端口都指向 RSP，
       从内存读出的 valM 必须覆盖递增后的 valE（Y86-64 规范）。 */
    reg_write(cpu, dstM, cpu->valM);
}

void update_pc(CPU *cpu)
{
    /* PC 更新的三种特殊来源，其余顺序执行 valP：
       call        -> valC（函数入口）
       jXX 且 cnd  -> valC（跳转目标）
       ret         -> valM（从栈里弹出的返回地址） */
    if (cpu->icode == I_CALL)
        cpu->pc = cpu->valC;
    else if (cpu->icode == I_JMP && cpu->cnd)
        cpu->pc = cpu->valC;
    else if (cpu->icode == I_RET)
        cpu->pc = cpu->valM;
    else
        cpu->pc = cpu->valP;
}