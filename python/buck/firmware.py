import fcntl
import re
import shutil
import struct
import subprocess
from functools import cache

from unicorn import (UC_ARCH_ARM, UC_HOOK_CODE, UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE,
                     UC_MODE_MCLASS, UC_MODE_THUMB, Uc)
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_SP,
                               UC_CPU_ARM_CORTEX_M4)

from . import params
from .embedded import Fault, State

ELF = params.ROOT / "build" / "firmware" / "buck_firmware.elf"
TOOLS = params.ROOT / ".tools" / "arm-gnu-toolchain" / "bin"
HANDLER, START_WAIT = "ADC1_2_IRQHandler", "gates_on_at_next_period"

PERIPHERAL_ACCESS = 8
BRANCH_REFILL = 3
INTERRUPT_OVERHEAD = 12 + 5 + 18 + 12

HRTIM, ADC1, ADC2 = 0x40016800, 0x50000000, 0x50000100
TIMER_A, COMMON = HRTIM + 0x80, HRTIM + 0x380
REGISTERS = dict(
    MCR=HRTIM, TIMACR=TIMER_A, TIMAISR=TIMER_A + 0x04, PERAR=TIMER_A + 0x14,
    CMP1AR=TIMER_A + 0x1C, CMP4AR=TIMER_A + 0x2C, DTAR=TIMER_A + 0x38, SETA1R=TIMER_A + 0x3C,
    RSTA1R=TIMER_A + 0x40, OUTAR=TIMER_A + 0x64, FLTAR=TIMER_A + 0x68,
    HRTIM_ISR=COMMON + 0x08, OENR=COMMON + 0x14, ODISR=COMMON + 0x18, ADC2R=COMMON + 0x40,
    FLTINR1=COMMON + 0x50, ADC1_ISR=ADC1, ADC1_CR=ADC1 + 0x08, ADC1_SMPR1=ADC1 + 0x14,
    ADC1_JSQR=ADC1 + 0x4C, ADC1_JDR1=ADC1 + 0x80, ADC1_JDR2=ADC1 + 0x84, ADC2_ISR=ADC2,
    ADC2_CR=ADC2 + 0x08, ADC2_JSQR=ADC2 + 0x4C, ADC2_JDR2=ADC2 + 0x84, ADC_CCR=ADC1 + 0x308,
    DAC3_MCR=0x5000103C, DAC3_DHR1=0x50001008, DAC3_DHR2=0x50001014,
    COMP1_CSR=0x40010200, COMP4_CSR=0x4001020C, RCC_CR=0x40021000, RCC_CFGR=0x40021008,
    RCC_PLLCFGR=0x4002100C, FLASH_ACR=0x40022000, PWR_CR5=0x40007080,
    GPIOA_MODER=0x48000000, GPIOA_AFRL=0x48000020, GPIOA_AFRH=0x48000024,
    GPIOC_MODER=0x48000800, GPIOC_IDR=0x48000810, NVIC_ISER0=0xE000E100,
    LPUART_BRR=0x4000800C, LPUART_ISR=0x4000801C, LPUART_TDR=0x40008028,
    IWDG_KR=0x40003000, CYCCNT=0xE0001004)
RESET_VALUES = dict(GPIOA_MODER=0xABFFFFFF, GPIOC_MODER=0xFFFFFFFF, PWR_CR5=0x100,
                    RCC_CR=0x500, RCC_CFGR=0x1, FLASH_ACR=0x40600)
REP_FLAG, DLL_READY = 1 << 4, 1 << 16
TRIP_FLAGS = {"current": 1 << 3, "voltage": 1 << 1}


def build():
    folder = params.ROOT / "build"
    folder.mkdir(exist_ok=True)
    with open(folder / "firmware.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        result = subprocess.run([params.ROOT / "tools" / "build_firmware.sh"],
                                capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(f"firmware build failed\n{result.stdout}{result.stderr}")


def available():
    local = TOOLS / "arm-none-eabi-gcc"
    return local.exists() or shutil.which(local.name) is not None


def tool(name, *arguments):
    local = TOOLS / f"arm-none-eabi-{name}"
    program = local if local.exists() else shutil.which(local.name)
    return subprocess.run([program, *arguments], capture_output=True, text=True,
                          check=True).stdout


@cache
def symbols(elf=ELF):
    rows = (line.split() for line in tool("nm", elf).splitlines())
    return {row[2]: int(row[0], 16) for row in rows if len(row) == 3}


@cache
def disassembly(elf=ELF):
    code, function = {}, None
    for line in tool("objdump", "-d", "-w", "--no-show-raw-insn", "-j", ".fast_code",
                     elf).splitlines():
        if match := re.match(r"[0-9a-f]+ <(\w+)>:", line):
            function = match[1]
        elif match := re.match(r"([0-9a-f]+):\t(\S+)(?:\t([^@]*))?", line):
            if match[2] != ".word":
                code[int(match[1], 16)] = (function, match[2], (match[3] or "").strip())
    return code


def register_count(operands):
    total = 0
    for item in re.search(r"\{(.*)\}", operands)[1].split(","):
        ends = [int(re.sub(r"\D", "", x) or 0) for x in item.split("-")]
        total += ends[-1] - ends[0] + 1 if len(ends) == 2 else 1
    return total


def cost(function, name, operands):
    base = name.split(".")[0]
    if base in ("bl", "blx", "bx"):
        return 1 + BRANCH_REFILL
    if base.startswith(("push", "pop", "ldm", "stm", "vpush", "vpop")):
        return 1 + register_count(operands) + (BRANCH_REFILL if "pc" in operands else 0)
    if base in ("cbz", "cbnz") or re.fullmatch(r"b(eq|ne|cs|cc|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)?",
                                               base):
        return 1 + BRANCH_REFILL
    if base.startswith(("ldr", "str", "vldr", "vstr")):
        words = 2 if base in ("ldrd", "strd") else 1
        local = "[sp" in operands or "[pc" in operands
        if function == HANDLER and not local:
            return 1 + PERIPHERAL_ACCESS * words
        return 1 + words + ("[pc" in operands)
    if base.startswith("vdiv"):
        return 15
    if base.startswith("v"):
        return 2
    if base in ("udiv", "sdiv"):
        return 12
    if base in ("mla", "mls", "umaal"):
        return 2
    return 1


def costs(elf=ELF):
    return {address: cost(*row) for address, row in disassembly(elf).items()}


def longest_path(name, elf=ELF):
    code, price, entry = disassembly(elf), costs(elf), symbols(elf)
    addresses = sorted(code)
    following = dict(zip(addresses, addresses[1:]))
    known, active = {}, set()

    def longest(address):
        if address in known:
            return known[address]
        if address in active:
            raise ValueError(f"loop at {address:#x}")
        active.add(address)
        _, mnemonic, operands = code[address]
        base = mnemonic.split(".")[0]
        total = price[address]
        if base == "bl":
            target = int(operands.split()[0], 16)
            if target != entry[START_WAIT]:
                total += longest(target)
            total += longest(following[address])
        elif base == "bx" or "pc}" in operands:
            pass
        elif base in ("cbz", "cbnz"):
            target = int(operands.split(",")[1].split()[0], 16)
            total += max(longest(target), longest(following[address]))
        elif base == "b":
            total += longest(int(operands.split()[0], 16))
        elif re.fullmatch(r"b(eq|ne|cs|cc|mi|pl|vs|vc|hi|ls|ge|lt|gt|le)", base):
            total += max(longest(int(operands.split()[0], 16)), longest(following[address]))
        else:
            total += longest(following[address])
        active.remove(address)
        known[address] = total
        return total

    return longest(entry[name])


def segments(elf):
    data = elf.read_bytes()
    offset, = struct.unpack_from("<I", data, 28)
    size, count = struct.unpack_from("<HH", data, 42)
    for k in range(count):
        kind, start, _, address, length = struct.unpack_from("<5I", data, offset + k * size)
        if kind == 1 and length:
            yield address, data[start:start + length]


class Emulator:
    RETURN = 0x0807FF00
    REGIONS = ((0x08000000, 0x80000), (0x10000000, 0x8000), (0x20000000, 0x18000),
               (0x40000000, 0x30000), (0x48000000, 0x2000), (0x50000000, 0x2000),
               (0xE0000000, 0x100000))

    def __init__(self, elf=ELF):
        self.symbols, self.price = symbols(elf), costs(elf)
        self.names = {address: name for name, address in REGISTERS.items()}
        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for start, size in self.REGIONS:
            self.uc.mem_map(start, size)
        for address, data in segments(elf):
            self.uc.mem_write(address, data)
        self.uart, self.writes = bytearray(), []
        self.gates_on, self.started = False, False
        self.cycles, self.longest_cycles, self.trips = 0, 0, 0
        for start, size in self.REGIONS[3:]:
            self.uc.hook_add(UC_HOOK_MEM_READ, self.before_read, None, start, start + size)
            self.uc.hook_add(UC_HOOK_MEM_WRITE, self.on_write, None, start, start + size)
        for name, value in RESET_VALUES.items():
            self.write(name, value)
        fast = min(self.price), max(self.price)
        self.uc.hook_add(UC_HOOK_CODE, self.on_instruction, None, *fast)
        self.boot()

    def read(self, address, size=4):
        address = REGISTERS.get(address, self.symbols.get(address, address))
        return int.from_bytes(self.uc.mem_read(address, size), "little")

    def write(self, address, value, size=4):
        address = REGISTERS.get(address, self.symbols.get(address, address))
        self.uc.mem_write(address, int(value).to_bytes(size, "little"))

    def on_instruction(self, uc, address, size, _):
        self.cycles += self.price.get(address, 0)

    def before_read(self, uc, access, address, size, value, _):
        name = self.names.get(address)
        if name == "RCC_CR":
            self.write(name, self.read(name) | (1 << 25))
        elif name == "RCC_CFGR":
            selected = self.read(name) & 3
            self.write(name, (self.read(name) & ~0xC) | selected << 2)
        elif name == "HRTIM_ISR":
            self.write(name, self.trips | DLL_READY)
        elif name in ("ADC1_CR", "ADC2_CR"):
            self.write(name, self.read(name) & ~(1 << 31))
        elif name in ("ADC1_ISR", "ADC2_ISR"):
            self.write(name, self.read(name) | 1)
        elif name == "LPUART_ISR":
            self.write(name, 1 << 7)
        elif name == "CYCCNT":
            self.write(name, (self.read(name) + 20) & 0xFFFFFFFF)
        elif name == "TIMAISR":
            waiting = uc.reg_read(UC_ARM_REG_PC) < self.symbols[HANDLER]
            self.write(name, REP_FLAG if waiting else 0)

    def on_write(self, uc, access, address, size, value, _):
        name = self.names.get(address)
        if name == "LPUART_TDR":
            self.uart.append(value)
        elif name == "OENR":
            self.gates_on = value == 3
        elif name == "ODISR":
            self.gates_on = self.gates_on and value != 3
        elif name == "MCR" and not self.started:
            self.started = True
            uc.emu_stop()
        if name:
            self.writes.append((name, value))

    def boot(self):
        stack, reset = struct.unpack("<II", self.uc.mem_read(0x08000000, 8))
        self.uc.reg_write(UC_ARM_REG_SP, stack)
        self.uc.emu_start(reset, 0, count=5_000_000)
        if not self.started:
            raise RuntimeError(f"firmware did not start the timer, stopped at "
                               f"{self.uc.reg_read(UC_ARM_REG_PC):#x}")
        self.writes.clear()

    def run_main(self, instructions):
        self.uc.emu_start(self.uc.reg_read(UC_ARM_REG_PC) | 1, 0, count=instructions)

    def interrupt(self, vout, vin, il):
        self.write("ADC1_JDR2", vout)
        self.write("ADC1_JDR1", vin)
        self.write("ADC2_JDR2", il)
        context = self.uc.context_save()
        self.uc.reg_write(UC_ARM_REG_SP, self.uc.reg_read(UC_ARM_REG_SP) - 256 & ~7)
        self.uc.reg_write(UC_ARM_REG_LR, self.RETURN | 1)
        self.cycles = 0
        self.uc.emu_start(self.symbols[HANDLER] | 1, self.RETURN, count=100_000)
        if self.uc.reg_read(UC_ARM_REG_PC) != self.RETURN:
            raise RuntimeError("interrupt did not return")
        self.longest_cycles = max(self.longest_cycles, self.cycles)
        self.uc.context_restore(context)

    def step(self, vout, vin, il, enable=True, trip=False):
        self.trips = TRIP_FLAGS["current"] if trip else 0
        self.write("enabled", enable, 1)
        self.interrupt(int(vout), int(vin), int(il))
        state, fault = (State(self.read(self.symbols["controller"] + k, 1)) if k == 1
                        else Fault(self.read(self.symbols["controller"] + k, 1)) for k in (1, 2))
        return self.read("CMP1AR") if self.gates_on else 0, self.gates_on, state, fault


def timing(p, elf=ELF):
    step = {name: longest_path(f"buck_compensator_{name}_step", elf)
            for name in ("fixed", "float")}
    handler = longest_path(HANDLER, elf)
    total = handler + INTERRUPT_OVERHEAD
    ready = p.adc_convert_cycles / p.adc_clock
    return dict(compensator_cycles=step, handler_cycles=handler,
                interrupt_overhead_cycles=INTERRUPT_OVERHEAD, total_cycles=total,
                total_time=total / p.sys_clock, data_ready=ready,
                finished=ready + total / p.sys_clock,
                share_of_period=total / p.sys_clock * p.fsw)
