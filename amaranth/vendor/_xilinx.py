import hashlib
import json
import re
import warnings
from abc import abstractmethod

from ..hdl import *
from ..hdl._ir import RequirePosedge
from ..lib.cdc import ResetSynchronizer
from ..lib import io, wiring
from ..build import *
from ..back import verilog
from .._toolchain.yosys import find_yosys, YosysError


__all__ = ["XilinxPlatform"]


class InnerBuffer(wiring.Component):
    """A private component used to implement ``lib.io`` buffers.

    Works like ``lib.io.Buffer``, with the following differences:

    - ``port.invert`` is ignored (handling the inversion is the outer buffer's responsibility)
    - ``t`` is per-pin inverted output enable
    """
    def __init__(self, direction, port):
        self.direction = direction
        self.port = port
        members = {}
        if direction is not io.Direction.Output:
            members["i"] = wiring.In(len(port))
        if direction is not io.Direction.Input:
            members["o"] = wiring.Out(len(port))
            members["t"] = wiring.Out(len(port))
        super().__init__(wiring.Signature(members).flip())

    def elaborate(self, platform):
        m = Module()

        for bit in range(len(self.port)):
            name = f"buf{bit}"
            if isinstance(self.port, io.SingleEndedPort):
                if self.direction is io.Direction.Input:
                    m.submodules[name] = Instance("IBUF",
                        i_I=self.port.io[bit],
                        o_O=self.i[bit],
                    )
                elif self.direction is io.Direction.Output:
                    m.submodules[name] = Instance("OBUFT",
                        i_T=self.t[bit],
                        i_I=self.o[bit],
                        o_O=self.port.io[bit],
                    )
                elif self.direction is io.Direction.Bidir:
                    m.submodules[name] = Instance("IOBUF",
                        i_T=self.t[bit],
                        i_I=self.o[bit],
                        o_O=self.i[bit],
                        io_IO=self.port.io[bit],
                    )
                else:
                    assert False # :nocov:
            elif isinstance(self.port, io.DifferentialPort):
                if self.direction is io.Direction.Input:
                    m.submodules[name] = Instance("IBUFDS",
                        i_I=self.port.p[bit],
                        i_IB=self.port.n[bit],
                        o_O=self.i[bit],
                    )
                elif self.direction is io.Direction.Output:
                    m.submodules[name] = Instance("OBUFTDS",
                        i_T=self.t[bit],
                        i_I=self.o[bit],
                        o_O=self.port.p[bit],
                        o_OB=self.port.n[bit],
                    )
                elif self.direction is io.Direction.Bidir:
                    m.submodules[name] = Instance("IOBUFDS",
                        i_T=self.t[bit],
                        i_I=self.o[bit],
                        o_O=self.i[bit],
                        io_IO=self.port.p[bit],
                        io_IOB=self.port.n[bit],
                    )
                else:
                    assert False # :nocov:
            else:
                raise TypeError(f"Unknown port type {self.port!r}")

        return m


class IOBuffer(io.Buffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        if self.direction is not io.Direction.Output:
            m.d.comb += self.i.eq(buf.i ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.d.comb += buf.o.eq(self.o ^ inv_mask)
            m.d.comb += buf.t.eq(~self.oe.replicate(len(self.port)))

        return m


def _make_dff(m, prefix, domain, d, q, *, iob=False, inv_clk=False):
    for bit in range(len(q)):
        kwargs = {}
        if iob:
            kwargs["a_IOB"] = "TRUE"
        m.submodules[f"{prefix}_ff{bit}"] = Instance("FDCE",
            i_C=~ClockSignal(domain) if inv_clk else ClockSignal(domain),
            i_CE=Const(1),
            i_CLR=Const(0),
            i_D=d[bit],
            o_Q=q[bit],
            **kwargs,
        )


class FFBuffer(io.FFBuffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        if self.direction is not io.Direction.Output:
            m.submodules += RequirePosedge(self.i_domain)
            i_inv = Signal.like(self.i)
            _make_dff(m, "i", self.i_domain, buf.i, i_inv, iob=True)
            m.d.comb += self.i.eq(i_inv ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.submodules += RequirePosedge(self.o_domain)
            o_inv = Signal.like(self.o)
            m.d.comb += o_inv.eq(self.o ^ inv_mask)
            _make_dff(m, "o", self.o_domain, o_inv, buf.o, iob=True)
            _make_dff(m, "oe", self.o_domain, ~self.oe.replicate(len(self.port)), buf.t, iob=True)

        return m


class DDRBufferVirtex2(io.DDRBuffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        if self.direction is not io.Direction.Output:
            m.submodules += RequirePosedge(self.i_domain)
            i0_inv = Signal(len(self.port))
            i1_inv = Signal(len(self.port))
            # First-generation input DDR register: basically just two FFs with opposite
            # clocks. Add a register on both outputs, so that they enter fabric on
            # the same clock edge, adding one cycle of latency.
            i0_ff = Signal(len(self.port))
            i1_ff = Signal(len(self.port))
            _make_dff(m, "i0", self.i_domain, buf.i, i0_ff, iob=True)
            _make_dff(m, "i1", self.i_domain, buf.i, i1_ff, iob=True, inv_clk=True)
            _make_dff(m, "i0_p", self.i_domain, i0_ff, i0_inv)
            _make_dff(m, "i1_p", self.i_domain, i1_ff, i0_inv)
            m.d.comb += self.i[0].eq(i0_inv ^ inv_mask)
            m.d.comb += self.i[1].eq(i1_inv ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.submodules += RequirePosedge(self.o_domain)
            o0_inv = Signal(len(self.port))
            o1_inv = Signal(len(self.port))
            o1_ff = Signal(len(self.port))
            m.d.comb += [
                o0_inv.eq(self.o[0] ^ inv_mask),
                o1_inv.eq(self.o[1] ^ inv_mask),
            ]
            _make_dff(m, "o1_p", self.o_domain, o1_inv, o1_ff)
            for bit in range(len(self.port)):
                m.submodules[f"o_ddr{bit}"] = Instance("FDDRCPE",
                    i_C0=ClockSignal(self.o_domain),
                    i_C1=~ClockSignal(self.o_domain),
                    i_CE=Const(1),
                    i_PRE=Const(0),
                    i_CLR=Const(0),
                    i_D0=o0_inv[bit],
                    i_D1=o1_ff[bit],
                    o_Q=buf.o[bit],
                )
            _make_dff(m, "oe", self.o_domain, ~self.oe.replicate(len(self.port)), buf.t, iob=True)

        return m


class DDRBufferSpartan3E(io.DDRBuffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        # On Spartan 3E/3A, the situation with DDR registers is messy: while the hardware
        # supports same-edge alignment, it does so by borrowing the resources of the other
        # pin in the differential pair (if any).  Since we cannot be sure if the other pin
        # is actually unused (or if the pin is even part of a differential pair in the first
        # place), we only use the hardware alignment feature in two cases:
        #
        # - differential inputs (since the other pin's input registers will be unused)
        # - true differential outputs (since they use only one pin's output registers,
        #   as opposed to pseudo-differential outputs that use both)
        TRUE_DIFF_S3EA = {
            "LVDS_33", "LVDS_25",
            "MINI_LVDS_33", "MINI_LVDS_25",
            "RSDS_33", "RSDS_25",
            "PPDS_33", "PPDS_25",
            "TMDS_33",
        }

        if self.direction is not io.Direction.Output:
            m.submodules += RequirePosedge(self.i_domain)
            i0_inv = Signal(len(self.port))
            i1_inv = Signal(len(self.port))
            if platform.family == "spartan6" or isinstance(self.port, io.DifferentialPort):
                # Second-generation input DDR register: hw realigns i1 to positive clock edge,
                # but also misaligns it with i0 input.  Re-register first input before it
                # enters fabric. This allows both inputs to enter fabric on the same clock
                # edge, and adds one cycle of latency.
                i0_ff = Signal(len(self.port))
                for bit in range(len(self.port)):
                    m.submodules[f"i_ddr{bit}"] = Instance("IDDR2",
                        p_DDR_ALIGNMENT="C0",
                        p_SRTYPE="ASYNC",
                        p_INIT_Q0=Const(0),
                        p_INIT_Q1=Const(0),
                        i_C0=ClockSignal(self.i_domain),
                        i_C1=~ClockSignal(self.i_domain),
                        i_CE=Const(1),
                        i_S=Const(0), i_R=Const(0),
                        i_D=buf.i[bit],
                        o_Q0=i0_ff[bit],
                        o_Q1=i1_inv[bit]
                    )
                _make_dff(m, "i0_p", self.i_domain, i0_ff, i0_inv)
            else:
                # No extra register available for hw alignment, use CLB registers.
                i0_ff = Signal(len(self.port))
                i1_ff = Signal(len(self.port))
                for bit in range(len(self.port)):
                    m.submodules[f"i_ddr{bit}"] = Instance("IDDR2",
                        p_DDR_ALIGNMENT="NONE",
                        p_SRTYPE="ASYNC",
                        p_INIT_Q0=Const(0),
                        p_INIT_Q1=Const(0),
                        i_C0=ClockSignal(self.i_domain),
                        i_C1=~ClockSignal(self.i_domain),
                        i_CE=Const(1),
                        i_S=Const(0), i_R=Const(0),
                        i_D=buf.i[bit],
                        o_Q0=i0_ff[bit],
                        o_Q1=i1_ff[bit]
                    )
                _make_dff(m, "i0_p", self.i_domain, i0_ff, i0_inv)
                _make_dff(m, "i1_p", self.i_domain, i1_ff, i0_inv)
            m.d.comb += self.i[0].eq(i0_inv ^ inv_mask)
            m.d.comb += self.i[1].eq(i1_inv ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.submodules += RequirePosedge(self.o_domain)
            o0_inv = Signal(len(self.port))
            o1_inv = Signal(len(self.port))
            m.d.comb += [
                o0_inv.eq(self.o[0] ^ inv_mask),
                o1_inv.eq(self.o[1] ^ inv_mask),
            ]
            for bit in range(len(self.port)):
                if platform.family == "spartan3e":
                    merge_ff = False
                elif platform.family.startswith("spartan3a"):
                    if isinstance(self.port, io.DifferentialPort):
                        iostd = self.port.p.metadata[bit].attrs.get("IOSTANDARD", "LVDS_25")
                        merge_ff = iostd in TRUE_DIFF_S3EA
                    else:
                        merge_ff = False
                else:
                    merge_ff = True
                if merge_ff:
                    m.submodules[f"o_ddr{bit}"] = Instance("ODDR2",
                        p_DDR_ALIGNMENT="C0",
                        p_SRTYPE="ASYNC",
                        p_INIT=Const(0),
                        i_C0=ClockSignal(self.o_domain),
                        i_C1=~ClockSignal(self.o_domain),
                        i_CE=Const(1),
                        i_S=Const(0),
                        i_R=Const(0),
                        i_D0=o0_inv[bit],
                        i_D1=o1_inv[bit],
                        o_Q=buf.o[bit],
                    )
                else:
                    o1_ff = Signal()
                    _make_dff(m, f"o1_p{bit}_", self.o_domain, o1_inv[bit], o1_ff)
                    m.submodules[f"o_ddr{bit}"] = Instance("ODDR2",
                        p_DDR_ALIGNMENT="NONE",
                        p_SRTYPE="ASYNC",
                        p_INIT=Const(0),
                        i_C0=ClockSignal(self.o_domain),
                        i_C1=~ClockSignal(self.o_domain),
                        i_CE=Const(1),
                        i_S=Const(0),
                        i_R=Const(0),
                        i_D0=o0_inv[bit],
                        i_D1=o1_ff,
                        o_Q=buf.o[bit],
                    )
            if platform.family == "spartan6":
                for bit in range(len(self.port)):
                    m.submodules[f"oe_ddr{bit}"] = Instance("ODDR2",
                        p_DDR_ALIGNMENT="C0",
                        p_SRTYPE="ASYNC",
                        p_INIT=Const(0),
                        i_C0=ClockSignal(self.o_domain),
                        i_C1=~ClockSignal(self.o_domain),
                        i_CE=Const(1),
                        i_S=Const(0),
                        i_R=Const(0),
                        i_D0=~self.oe,
                        i_D1=~self.oe,
                        o_Q=buf.t[bit],
                    )
            else:
                _make_dff(m, "oe", self.o_domain, ~self.oe.replicate(len(self.port)), buf.t, iob=True)

        return m


class DDRBufferVirtex4(io.DDRBuffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        if self.direction is not io.Direction.Output:
            m.submodules += RequirePosedge(self.i_domain)
            i0_inv = Signal(len(self.port))
            i1_inv = Signal(len(self.port))
            for bit in range(len(self.port)):
                m.submodules[f"i_ddr{bit}"] = Instance("IDDR",
                    p_DDR_CLK_EDGE="SAME_EDGE_PIPELINED",
                    p_SRTYPE="ASYNC",
                    p_INIT_Q1=Const(0),
                    p_INIT_Q2=Const(0),
                    i_C=ClockSignal(self.i_domain),
                    i_CE=Const(1),
                    i_S=Const(0), i_R=Const(0),
                    i_D=buf.i[bit],
                    o_Q1=i0_inv[bit],
                    o_Q2=i1_inv[bit]
                )
            m.d.comb += self.i[0].eq(i0_inv ^ inv_mask)
            m.d.comb += self.i[1].eq(i1_inv ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.submodules += RequirePosedge(self.o_domain)
            o0_inv = Signal(len(self.port))
            o1_inv = Signal(len(self.port))
            m.d.comb += [
                o0_inv.eq(self.o[0] ^ inv_mask),
                o1_inv.eq(self.o[1] ^ inv_mask),
            ]
            for bit in range(len(self.port)):
                m.submodules[f"o_ddr{bit}"] = Instance("ODDR",
                    p_DDR_CLK_EDGE="SAME_EDGE",
                    p_SRTYPE="ASYNC",
                    p_INIT=Const(0),
                    i_C=ClockSignal(self.o_domain),
                    i_CE=Const(1),
                    i_S=Const(0),
                    i_R=Const(0),
                    i_D1=o0_inv[bit],
                    i_D2=o1_inv[bit],
                    o_Q=buf.o[bit],
                )
            _make_dff(m, "oe", self.o_domain, ~self.oe.replicate(len(self.port)), buf.t, iob=True)

        return m


class DDRBufferUltrascale(io.DDRBuffer):
    def elaborate(self, platform):
        m = Module()

        m.submodules.buf = buf = InnerBuffer(self.direction, self.port)
        inv_mask = sum(inv << bit for bit, inv in enumerate(self.port.invert))

        if self.direction is not io.Direction.Output:
            m.submodules += RequirePosedge(self.i_domain)
            i0_inv = Signal(len(self.port))
            i1_inv = Signal(len(self.port))
            for bit in range(len(self.port)):
                m.submodules[f"i_ddr{bit}"] = Instance("IDDRE1",
                    p_DDR_CLK_EDGE="SAME_EDGE_PIPELINED",
                    p_IS_C_INVERTED=Const(0),
                    p_IS_CB_INVERTED=Const(1),
                    i_C=ClockSignal(self.i_domain),
                    i_CB=ClockSignal(self.i_domain),
                    i_R=Const(0),
                    i_D=buf.i[bit],
                    o_Q1=i0_inv[bit],
                    o_Q2=i1_inv[bit]
                )
            m.d.comb += self.i[0].eq(i0_inv ^ inv_mask)
            m.d.comb += self.i[1].eq(i1_inv ^ inv_mask)

        if self.direction is not io.Direction.Input:
            m.submodules += RequirePosedge(self.o_domain)
            o0_inv = Signal(len(self.port))
            o1_inv = Signal(len(self.port))
            m.d.comb += [
                o0_inv.eq(self.o[0] ^ inv_mask),
                o1_inv.eq(self.o[1] ^ inv_mask),
            ]
            for bit in range(len(self.port)):
                m.submodules[f"o_ddr{bit}"] = Instance("ODDRE1",
                    p_SRVAL=Const(0),
                    i_C=ClockSignal(self.o_domain),
                    i_SR=Const(0),
                    i_D1=o0_inv[bit],
                    i_D2=o1_inv[bit],
                    o_Q=buf.o[bit],
                )
            _make_dff(m, "oe", self.o_domain, ~self.oe.replicate(len(self.port)), buf.t, iob=True)

        return m


class _OOCBlock:
    """A module synthesized out of context by the Vivado toolchain; see
    :meth:`XilinxPlatform.add_ooc_block`."""

    def __init__(self, module, files, constraints):
        self.module      = module
        self.files       = files
        self.constraints = constraints


def _split_rtlil(rtlil_text):
    # Split RTLIL text into the lines outside any module and one chunk per module. A chunk runs
    # from the module's attributes to its `end`, and records the types of the cells it contains.
    preamble = []
    modules  = {}
    pending  = []
    current  = None
    for line in rtlil_text.splitlines(keepends=True):
        if current is None:
            if line.startswith("attribute "):
                pending.append(line)
            elif line.startswith("module "):
                name, = line.split()[1:]
                current = (name, pending + [line], [])
                pending = []
            elif line.strip():
                preamble += pending
                preamble.append(line)
                pending = []
        else:
            name, lines, cell_types = current
            lines.append(line)
            if line.startswith("  cell "):
                cell_types.append(line.split()[1])
            elif line.rstrip("\r\n") == "end":
                modules[name] = ("".join(lines), cell_types)
                current = None
    assert current is None and not pending
    return "".join(preamble), modules


def _hdl_scan(filename, text):
    # Collect the identifiers in a Verilog, SystemVerilog, or VHDL source file outside of comments,
    # and the names of the modules, packages, and other design units it defines. String literals
    # are kept, so that the identifiers err on the side of including a name. VHDL names are folded
    # to lower case.
    if filename.endswith((".vhd", ".vhdl")):
        comment_re    = r'--[^\n]*|/\*.*?(?:\*/|$)|("[^"\n]*"?)'
        identifier_re = r'[A-Za-z][A-Za-z0-9_]*|\\[^\\\n]*\\?'
        unit_re       = (r'\b(?:entity\s+(\w+)\s+is|package\s+(?:body\s+)?(\w+)\s+is'
                         r'|configuration\s+(\w+)\s+of)\b')
        fold          = str.lower
        flags         = re.IGNORECASE
    else:
        comment_re    = r'//[^\n]*|/\*.*?(?:\*/|$)|("(?:[^"\\\n]|\\.)*"?)'
        identifier_re = r'[A-Za-z_][A-Za-z0-9_$]*|\\\S+'
        unit_re       = (r'\b(?:module|macromodule|interface|program|primitive|package|checker'
                         r'|config)\s+(?:(?:automatic|static)\s+)?([A-Za-z_][A-Za-z0-9_$]*|\\\S+)')
        fold          = lambda name: name
        flags         = 0
    text = re.sub(comment_re, lambda match: match.group(1) or " ", text, flags=re.DOTALL)
    def unescape(name):
        return name.strip("\\") if name.startswith("\\") else name
    identifiers = {fold(unescape(name)) for name in re.findall(identifier_re, text)}
    units = {fold(unescape(name)) for match in re.finditer(unit_re, text, flags)
                                  for name in match.groups() if name}
    return identifiers, units


def _strip_src_attrs(text):
    # Remove the `src` attributes that Yosys emits in Verilog, such as `(* src = "top.py:12" *)`,
    # which name the source locations of the design; a line that holds only an attribute is removed
    # whole. They do not affect synthesis, but change whenever an unrelated edit moves a line.
    attr = r'(?:\(\*|/\*) src = "(?:[^"\\\n]|\\.)*" (?:\*\)|\*/)'
    text = re.sub(rf"^[ \t]*{attr}[ \t]*\n", "", text, flags=re.MULTILINE)
    return re.sub(rf"{attr} ?", "", text)


_VERILOG_KEYWORDS = frozenset("""
    always and assign automatic begin buf bufif0 bufif1 case casex casez cell cmos config deassign
    default defparam design disable edge else end endcase endconfig endfunction endgenerate
    endmodule endprimitive endspecify endtable endtask event for force forever fork function
    generate genvar highz0 highz1 if ifnone incdir include initial inout input instance integer
    join large liblist library localparam macromodule medium module nand negedge nmos nor
    noshowcancelled not notif0 notif1 or output parameter pmos posedge primitive pull0 pull1
    pulldown pullup pulsestyle_ondetect pulsestyle_onevent rcmos real realtime reg release repeat
    rnmos rpmos rtran rtranif0 rtranif1 scalared showcancelled signed small specify specparam
    strong0 strong1 supply0 supply1 table task time tran tranif0 tranif1 tri tri0 tri1 triand
    trior trireg unsigned use uwire vectored wait wand weak0 weak1 while wire wor xnor xor
""".split())


def _verilog_identifier(name):
    # Escape names in the same way as the Verilog backend of Yosys.
    if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name) and name not in _VERILOG_KEYWORDS:
        return name
    return f"\\{name} "


def _verilog_stub(module, ports):
    # A black box declaration of `module`, with `ports` being a list of (name, direction, width,
    # offset, upto) tuples, for synthesizing a design that instantiates the module before the
    # module itself has been synthesized.
    lines = ["(* black_box *)\n",
             f"module {_verilog_identifier(module)}("
             f"{', '.join(_verilog_identifier(name) for name, *_ in ports)});\n"]
    for name, direction, width, offset, upto in ports:
        if width == 1 and offset == 0:
            bits = ""
        elif upto:
            bits = f"[{offset}:{offset + width - 1}] "
        else:
            bits = f"[{offset + width - 1}:{offset}] "
        lines.append(f"  {direction} {bits}{_verilog_identifier(name)};\n")
    lines.append("endmodule\n")
    return "".join(lines)


def _verilog_file_ports(module, files):
    # The ports of `module` as declared by Verilog or SystemVerilog `files`, a list of (name, text)
    # pairs, with the default values of its parameters, as a list of (name, direction, width,
    # offset, upto) tuples; or None if they cannot be determined. The files are read by Yosys as
    # libraries, so that only the module headers need to be understood.
    script = []
    for filename, text in files:
        delimiter = "AMARANTH_EOF"
        while delimiter in text:
            delimiter += "_"
        mode = " -sv" if filename.endswith(".sv") else ""
        script.append(f"read_verilog -lib{mode} <<{delimiter}\n{text}\n{delimiter}")
    script.append("write_json")
    try:
        output = find_yosys(lambda ver: ver >= (0, 40)).run(
            ["-q", "-"], "\n".join(script), ignore_warnings=True)
        ports = json.loads(output)["modules"][module]["ports"]
    except (YosysError, ValueError, KeyError):
        return None
    return [(name, port["direction"], len(port["bits"]), port.get("offset", 0),
             bool(port.get("upto", 0)))
            for name, port in ports.items()]


def _instance_ports(design, modules):
    # The ports with which `Instance`s in the design instantiate each of `modules`.
    instance_ports = {}
    def visit(fragment):
        if isinstance(fragment, Instance) and fragment.type in modules:
            if fragment.parameters:
                raise ValueError(f"Out-of-context block {fragment.type!r} is instantiated with "
                                 f"parameters, which out-of-context synthesis cannot apply")
            ports = instance_ports.setdefault(fragment.type, {})
            for port_name, (value, kind) in fragment.ports.items():
                direction = {"i": "input", "o": "output", "io": "inout"}[kind]
                port = (port_name, direction, len(value), 0, False)
                if ports.setdefault(port_name, port) != port:
                    raise ValueError(f"Out-of-context block {fragment.type!r} is instantiated "
                                     f"with different directions or widths of port "
                                     f"{port_name!r}")
        for subfragment, _name, _src_loc in fragment.subfragments:
            visit(subfragment)
    if design is not None:
        visit(design.fragment)
    return instance_ports


def _rtlil_ports(chunk):
    # The ports of an RTLIL module, in the order of their indices.
    ports = []
    for line in chunk.splitlines():
        tokens = line.split()
        if not tokens or tokens[0] != "wire":
            continue
        width, offset, upto, direction, index = 1, 0, False, None, None
        position = 1
        while position < len(tokens) - 1:
            token = tokens[position]
            if token in ("width", "offset"):
                value = int(tokens[position + 1])
                if token == "width":
                    width = value
                else:
                    offset = value
                position += 2
            elif token in ("input", "output", "inout"):
                direction, index = token, int(tokens[position + 1])
                position += 2
            else:
                upto = upto or token == "upto"
                position += 1
        if direction is not None:
            name = tokens[-1]
            ports.append((index, (name[1:] if name.startswith("\\") else name,
                                  direction, width, offset, upto)))
    return [port for _, port in sorted(ports)]


class _VivadoOOCPlan:
    """The out-of-context blocks of a design: the Verilog source of the top-level design and of
    each block, the blocks instantiated directly by each of them, and the order in which the blocks
    are synthesized."""

    def __init__(self, platform, rtlil_text, name):
        blocks = platform._ooc_blocks
        preamble, modules = _split_rtlil(rtlil_text)

        top = f"\\{name}"
        assert top in modules
        rtlil_names = {f"\\{module}": module for module in blocks}
        if top in rtlil_names:
            raise ValueError(f"Out-of-context block {name!r} is the top-level module of the "
                             f"design")
        stems = {}
        for module in blocks:
            stem = platform._vivado_ooc_stem(name, module)
            if stem in stems:
                raise ValueError(f"Out-of-context blocks {stems[stem]!r} and {module!r} would "
                                 f"both use the file name prefix {name}_ooc_{stem}")
            stems[stem] = module

        all_cell_types = {cell_type for _, cell_types in modules.values()
                                    for cell_type in cell_types}
        for rtlil_name, module in rtlil_names.items():
            if rtlil_name in modules:
                continue
            if module.startswith(f"{name}."):
                raise ValueError(f"Out-of-context block {module!r} is not defined by the design")
            if not blocks[module].files:
                raise ValueError(f"Out-of-context block {module!r} is not defined by the design, "
                                 f"and no files defining it were given")

        owned_files = {}
        for module, block in blocks.items():
            for filename in block.files:
                if filename not in platform.extra_files:
                    raise ValueError(f"File {filename!r} of out-of-context block {module!r} has "
                                     f"not been added to the platform")
                if filename in owned_files:
                    raise ValueError(f"File {filename!r} is used by out-of-context blocks "
                                     f"{owned_files[filename]!r} and {module!r}")
                owned_files[filename] = module
        self.owned_files = owned_files

        source_suffixes = (".v", ".sv", ".vhd", ".vhdl")
        # The `src` attributes that Yosys emits name the source files of the design, which may
        # have the same names as modules; they do not instantiate anything.
        def scan(filename):
            text = platform.extra_files[filename]
            if filename.endswith((".v", ".sv")):
                text = _strip_src_attrs(text)
            return _hdl_scan(filename, text)
        scans = {filename: scan(filename)
                 for filename in platform.extra_files
                 if filename.endswith(source_suffixes) or filename in owned_files}
        def mentions(filename, module):
            if filename.endswith((".vhd", ".vhdl")):
                module = module.lower()
            return module in scans[filename][0]

        # A block instantiates the blocks defined by files whose module names are mentioned by its
        # own files. This is how a block defined by files contains other such blocks.
        file_blocks = [module for module in blocks if f"\\{module}" not in modules]
        file_children = {
            module: [child for child in file_blocks
                     if child != module and any(mentions(filename, child)
                                                for filename in block.files)]
            for module, block in blocks.items()
        }

        # Collect the modules a part of the design consists of, and the blocks it instantiates;
        # the traversal stops at the blocks, which are separate parts.
        def collect(root):
            contents, children, externals = set(), [], set()
            def visit(rtlil_name):
                if rtlil_name in contents:
                    return
                contents.add(rtlil_name)
                for cell_type in modules[rtlil_name][1]:
                    if cell_type in rtlil_names:
                        if rtlil_names[cell_type] not in children:
                            children.append(rtlil_names[cell_type])
                    elif cell_type in modules:
                        visit(cell_type)
                    elif cell_type.startswith("\\"):
                        externals.add(cell_type[1:])
            visit(root)
            # Emit the modules in the order of the original design, to keep the output stable.
            return ([rtlil_name for rtlil_name in modules if rtlil_name in contents], children,
                    externals)

        # Vivado cannot synthesize a module with an escaped name, such as `\top.cpu`, as the top
        # module of a run; give the blocks defined by the design plain names.
        self.verilog_names = {}
        renames = {}
        for module in blocks:
            rtlil_name = f"\\{module}"
            if rtlil_name in modules:
                verilog_name = f"{name}_ooc_{platform._vivado_ooc_stem(name, module)}"
                if f"\\{verilog_name}" in modules or f"\\{verilog_name}" in all_cell_types:
                    raise ValueError(f"Out-of-context block {module!r} cannot be renamed to "
                                     f"{verilog_name!r}, since a module with that name exists")
                renames[rtlil_name] = f"\\{verilog_name}"
            else:
                verilog_name = module
            self.verilog_names[module] = verilog_name

        def rename(chunk):
            lines = chunk.splitlines(keepends=True)
            for index, line in enumerate(lines):
                if line.startswith("module "):
                    rtlil_name, = line.split()[1:]
                    if rtlil_name in renames:
                        lines[index] = f"module {renames[rtlil_name]}\n"
                elif line.startswith("  cell "):
                    cell_type = line.split()[1]
                    if cell_type in renames:
                        lines[index] = line.replace(f"cell {cell_type} ",
                                                    f"cell {renames[cell_type]} ", 1)
            return "".join(lines)

        def convert(contents):
            return verilog._convert_rtlil_text(
                preamble + "".join(rename(modules[rtlil_name][0]) for rtlil_name in contents),
                strip_internal_attrs=True)

        top_contents, self.top_children, _ = collect(top)
        self.top_verilog = convert(top_contents)

        self.verilog  = {}
        self.children = {}
        externals     = {}
        for module in blocks:
            rtlil_name = f"\\{module}"
            if rtlil_name in modules:
                contents, self.children[module], externals[module] = collect(rtlil_name)
                self.verilog[module] = convert(contents)
            else:
                self.children[module], externals[module] = [], set()
            for child in file_children[module]:
                if child not in self.children[module]:
                    self.children[module].append(child)

        # The synthesis of a block reads its own files, and those of the files not used only by
        # any block that define a module or another design unit it needs: one instantiated by its
        # part of the design, or mentioned by a file it reads, transitively. A file that defines no
        # design unit that can be found is read by every block. A file of another kind, such as an
        # include file or a memory image, is included in the cache key of a block when its name is
        # mentioned by a file the block reads.
        shared_files = [filename for filename in platform.iter_files(*source_suffixes)
                        if filename not in owned_files]
        definers = {}
        for filename in shared_files:
            for unit in scans[filename][1]:
                definers.setdefault(unit, []).append(filename)
        always_read = [filename for filename in shared_files if not scans[filename][1]]
        self._sources = {}
        self._mentioned_files = {}
        for module, block in blocks.items():
            read  = set(block.files) | set(always_read)
            names = set(externals[module])
            for filename in read:
                names |= scans[filename][0]
            seen = set()
            while names - seen:
                name = (names - seen).pop()
                seen.add(name)
                for filename in definers.get(name, []) + definers.get(name.lower(), []):
                    if filename not in read:
                        read.add(filename)
                        names |= scans[filename][0]
            self._sources[module] = \
                [filename for filename in platform.iter_files(*source_suffixes)
                 if filename in read and owned_files.get(filename, module) == module]
            texts = [platform.extra_files[filename] for filename in self._sources[module]]
            texts += [platform.extra_files[filename] for filename in block.files
                      if filename not in self._sources[module]]
            self._mentioned_files[module] = sorted(
                filename for filename in platform.extra_files
                if filename not in read and not filename.endswith(source_suffixes + (".xdc",))
                and any(filename in text for text in texts))

        reachable = set()
        def reach(module):
            if module not in reachable:
                reachable.add(module)
                for child in self.children[module]:
                    reach(child)
        for module in self.top_children:
            reach(module)
        for module in blocks:
            if module not in reachable:
                raise ValueError(f"Out-of-context block {module!r} is not instantiated in the "
                                 f"design")

        # A block whose interface is known has a black box stub: a block defined by the design, a
        # block defined by files that the design instantiates with `Instance` (with the ports the
        # design connects), and a block defined by Verilog files that only other blocks defined by
        # files instantiate (with the ports its own files declare).
        instance_ports = _instance_ports(platform._design, file_blocks)
        self.stubs = {}
        for module in blocks:
            rtlil_name = f"\\{module}"
            if rtlil_name in modules:
                self.stubs[module] = _verilog_stub(self.verilog_names[module],
                                                   _rtlil_ports(modules[rtlil_name][0]))
            elif module in instance_ports:
                self.stubs[module] = _verilog_stub(module, list(instance_ports[module].values()))
            else:
                ports = platform._vivado_ooc_file_ports(module)
                if ports is None:
                    warnings.warn(f"The ports of out-of-context block {module!r} cannot be "
                                  f"determined from its files, so the blocks instantiating it "
                                  f"are synthesized after it, against its checkpoint",
                                  stacklevel=2)
                else:
                    self.stubs[module] = _verilog_stub(module, ports)

        # The synthesis of a part reads the stubs of the blocks it instantiates that have one, and
        # the checkpoints of the others, which must be synthesized first. Every block is put into
        # the black box cells of its instances after the synthesis of the top-level design.
        self.stub_children = {module: [child for child in children if child in self.stubs]
                              for module, children in self.children.items()}
        self.dcp_children  = {module: [child for child in children if child not in self.stubs]
                              for module, children in self.children.items()}
        assert all(child in self.stubs for child in self.top_children)

        checked = set()
        def check_cycles(module, path=()):
            if module in path:
                cycle = path[path.index(module):] + (module,)
                raise ValueError(f"Out-of-context blocks instantiate each other: "
                                 f"{' -> '.join(map(repr, cycle))}")
            if module not in checked:
                for child in self.children[module]:
                    check_cycles(child, path + (module,))
                checked.add(module)
        for module in self.top_children:
            check_cycles(module)

        self.levels = []
        level_of = {}
        def level(module):
            if module not in level_of:
                level_of[module] = 1 + max(map(level, self.dcp_children[module]), default=-1)
            return level_of[module]
        for module in blocks:
            index = level(module)
            while len(self.levels) <= index:
                self.levels.append([])
            self.levels[index].append(module)

        self.fill_order = []
        def order(module):
            if module not in self.fill_order:
                for child in self.children[module]:
                    order(child)
                self.fill_order.insert(0, module)
        for module in reversed(self.top_children):
            order(module)

    def key(self, platform, module, synth_design_opts):
        """Cache key of a block: covers every input of its synthesis, other than the version of
        Vivado, which is only known when the build runs."""
        block = platform._ooc_blocks[module]
        sha = hashlib.sha256()
        def feed(data):
            if isinstance(data, str):
                data = data.encode("utf-8")
            sha.update(f"{len(data)}:".encode("ascii"))
            sha.update(data)
        feed("amaranth-vivado-ooc-2")
        feed(platform._part)
        feed(module)
        feed(synth_design_opts)
        feed(block.constraints or "")
        feed(_strip_src_attrs(self.verilog.get(module, "")))
        for filename in sorted(self.source_files(platform, module)):
            feed(filename)
            contents = platform.extra_files[filename]
            if filename.endswith((".v", ".sv")):
                contents = _strip_src_attrs(contents)
            feed(contents)
        for filename in self._mentioned_files[module]:
            feed(filename)
            feed(platform.extra_files[filename])
        for child in sorted(self.stub_children[module]):
            feed(child)
            feed(self.stubs[child])
        for child in sorted(self.dcp_children[module]):
            feed(self.key(platform, child, synth_design_opts))
        return sha.hexdigest()

    def source_files(self, platform, module):
        """Additional source files read by the synthesis of a block: its own files and the files
        not used only by any block that it needs."""
        return list(self._sources[module])

    def synth_sources(self, platform, name, module):
        """Files read by the synthesis of a block: additional source files, the Verilog source of
        the block, and the stubs or the checkpoints of the blocks it instantiates."""
        sources = self.source_files(platform, module)
        if module in self.verilog:
            sources.append(f"{name}_ooc_{platform._vivado_ooc_stem(name, module)}.v")
        for child in self.stub_children[module]:
            sources.append(f"{name}_ooc_{platform._vivado_ooc_stem(name, child)}_stub.v")
        for child in self.dcp_children[module]:
            sources.append(f"{name}_ooc_{platform._vivado_ooc_stem(name, child)}.dcp")
        return sources

    def synth_constraints(self, platform, name, module):
        """Constraint files read by the synthesis of a block."""
        if platform._ooc_blocks[module].constraints is None:
            return []
        return [f"{name}_ooc_{platform._vivado_ooc_stem(name, module)}.xdc"]


class XilinxPlatform(TemplatedPlatform):
    """
    .. rubric:: Vivado toolchain

    Required tools:
        * ``vivado``

    The environment is populated by running the script specified in the environment variable
    ``AMARANTH_ENV_VIVADO``, if present.

    Available overrides:
        * ``script_after_read``: inserts commands after ``read_xdc`` in Tcl script.
        * ``synth_design_opts``: sets options for ``synth_design``.
        * ``script_after_synth``: inserts commands after ``synth_design`` in Tcl script.
        * ``script_after_opt``: inserts commands after ``opt_design`` in Tcl script.
        * ``script_after_place``: inserts commands after ``place_design`` in Tcl script.
        * ``script_after_route``: inserts commands after ``route_design`` in Tcl script.
        * ``post_route_phys_opt``: if set to false, ``phys_opt_design`` is not run after
          ``route_design``; it is run by default.
        * ``script_before_bitstream``: inserts commands before ``write_bitstream`` in Tcl script.
        * ``script_after_bitstream``: inserts commands after ``write_bitstream`` in Tcl script.
        * ``add_constraints``: inserts commands in XDC file.
        * ``vivado_opts``: adds extra options for ``vivado``.
        * ``ooc_cache_dir``: names a directory in which the checkpoints of out-of-context blocks
          are cached; see :meth:`add_ooc_block`.
        * ``ooc_jobs``: sets the maximum number of out-of-context synthesis runs that execute at
          once; by default, the number of processors of the machine running Vivado.

    Build products:
        * ``{{name}}.log``: Vivado log.
        * ``{{name}}_timing_synth.rpt``: Vivado report.
        * ``{{name}}_utilization_hierarchical_synth.rpt``: Vivado report.
        * ``{{name}}_utilization_synth.rpt``: Vivado report.
        * ``{{name}}_utilization_hierarchical_place.rpt``: Vivado report.
        * ``{{name}}_utilization_place.rpt``: Vivado report.
        * ``{{name}}_io.rpt``: Vivado report.
        * ``{{name}}_control_sets.rpt``: Vivado report.
        * ``{{name}}_clock_utilization.rpt``:  Vivado report.
        * ``{{name}}_route_status.rpt``: Vivado report.
        * ``{{name}}_drc.rpt``: Vivado report.
        * ``{{name}}_methodology.rpt``: Vivado report.
        * ``{{name}}_timing.rpt``: Vivado report.
        * ``{{name}}_power.rpt``: Vivado report.
        * ``{{name}}_route.dcp``: Vivado design checkpoint.
        * ``{{name}}_synth.dcp``: Vivado design checkpoint of the top-level design, synthesized
          against the stubs of out-of-context blocks.
        * ``{{name}}_ooc_{{block}}.dcp``: Vivado design checkpoint of an out-of-context block.
        * ``{{name}}_ooc_{{block}}_stub.v``: black box stub of an out-of-context block.
        * ``{{name}}.bit``: binary bitstream with metadata.
        * ``{{name}}.bin``: binary bitstream.

    .. rubric:: ISE toolchain

    Required tools:
        * ``xst``
        * ``ngdbuild``
        * ``map``
        * ``par``
        * ``bitgen``

    The environment is populated by running the script specified in the environment variable
    ``AMARANTH_ENV_ISE``, if present.

    Available overrides:
        * ``script_after_run``: inserts commands after ``run`` in XST script.
        * ``add_constraints``: inserts commands in UCF file.
        * ``xst_opts``: adds extra options for ``xst``.
        * ``ngdbuild_opts``: adds extra options for ``ngdbuild``.
        * ``map_opts``: adds extra options for ``map``.
        * ``par_opts``: adds extra options for ``par``.
        * ``bitgen_opts``: adds extra and overrides default options for ``bitgen``;
          default options: ``-g Compress``.

    Build products:
        * ``{{name}}.srp``: synthesis report.
        * ``{{name}}.ngc``: synthesized RTL.
        * ``{{name}}.bld``: NGDBuild log.
        * ``{{name}}.ngd``: design database.
        * ``{{name}}_map.map``: MAP log.
        * ``{{name}}_map.mrp``: mapping report.
        * ``{{name}}_map.ncd``: mapped netlist.
        * ``{{name}}.pcf``: physical constraints.
        * ``{{name}}_par.par``: PAR log.
        * ``{{name}}_par_pad.txt``: I/O usage report.
        * ``{{name}}_par.ncd``: place and routed netlist.
        * ``{{name}}.drc``: DRC report.
        * ``{{name}}.bgn``: BitGen log.
        * ``{{name}}.bit``: binary bitstream with metadata.
        * ``{{name}}.bin``: raw binary bitstream.

    .. rubric:: Symbiflow toolchain

    Required tools:
        * ``symbiflow_synth``
        * ``symbiflow_pack``
        * ``symbiflow_place``
        * ``symbiflow_route``
        * ``symbiflow_write_fasm``
        * ``symbiflow_write_bitstream``

    The environment is populated by running the script specified in the environment variable
    ``AMARANTH_ENV_SYMBIFLOW``, if present.

    Available overrides:
        * ``add_constraints``: inserts commands in XDC file.

    .. rubric:: Xray toolchain

    Required tools:
        * ``yosys``
        * ``nextpnr-xilinx``
        * ``fasm2frames``
        * ``xc7frames2bit``

    The environment is populated by running the script specified in the environment variable
    ``AMARANTH_ENV_XRAY``, if present.
    """

    toolchain = None # selected when creating platform

    device  = property(abstractmethod(lambda: None))
    package = property(abstractmethod(lambda: None))
    speed   = property(abstractmethod(lambda: None))

    @property
    def _part(self):
        if self.family in {"ultrascale", "ultrascaleplus"}:
            return f"{self.device}-{self.package}-{self.speed}"
        else:
            return f"{self.device}{self.package}-{self.speed}"

    @property
    def vendor_toolchain(self):
        return self.toolchain in ["Vivado", "ISE"]

    # Vivado templates

    _vivado_required_tools = ["vivado"]
    _vivado_file_templates = {
        **TemplatedPlatform.build_script_templates,
        "build_{{name}}.sh": r"""
            #!/bin/sh
            # {{autogenerated}}
            set -e{{verbose("x")}}
            if [ -z "$BASH" ] ; then exec /bin/bash "$0" "$@"; fi
            [ -n "${{platform._toolchain_env_var}}" ] && . "${{platform._toolchain_env_var}}"
            {{emit_commands("sh")}}
        """,
        "{{name}}.v": r"""
            /* {{autogenerated}} */
            {% if platform._ooc_blocks -%}
                {{platform._vivado_ooc_plan(emit_rtlil(), name).top_verilog}}
            {% else -%}
                {{emit_verilog()}}
            {%- endif %}
        """,
        "{{name}}.debug.v": r"""
            /* {{autogenerated}} */
            {{emit_debug_verilog()}}
        """,
        "{{name}}.tcl": r"""
            # {{autogenerated}}
            create_project -force -name {{name}} -part {{platform._part}}
            {% if platform._ooc_blocks %}
                {% set ooc = platform._vivado_ooc_plan(emit_rtlil(), name) %}
                {% set ooc_synth_opts = get_override("synth_design_opts")|default("") %}
            {% endif %}
            {% for file in platform.iter_files(".v", ".sv", ".vhd", ".vhdl") -%}
                {% if not platform._ooc_blocks or file not in ooc.owned_files -%}
                    add_files {{file|tcl_quote}}
                {% endif %}
            {% endfor %}
            add_files {{name}}.v
            {% if platform._ooc_blocks %}
            {% for module in ooc.top_children %}
            add_files {{name}}_ooc_{{platform._vivado_ooc_stem(name, module)}}_stub.v
            {% endfor %}
            {% endif %}
            read_xdc {{name}}.xdc
            {% for file in platform.iter_files(".xdc") -%}
                read_xdc {{file|tcl_quote}}
            {% endfor %}
            {{get_override("script_after_read")|default("# (script_after_read placeholder)")}}
            {% if platform._ooc_blocks %}
                set ooc_cache_dir {{get_override("ooc_cache_dir")|default("")|tcl_quote}}
                set ooc_jobs {{get_override("ooc_jobs")|default("")|tcl_quote}}
                set ooc_version [version -short]
                set ooc_constrset [current_fileset -constrset]
                set ooc_pending [list]
                set ooc_running [list]
                proc amaranth_ooc_entry {key} {
                    global ooc_cache_dir ooc_version
                    return [file join $ooc_cache_dir $key $ooc_version]
                }
                proc amaranth_ooc_block {module top key dcp run sources constraints opts} {
                    global ooc_cache_dir ooc_pending
                    if {$ooc_cache_dir eq ""} {
                        puts "Amaranth: out-of-context block $module: no cache, synthesizing"
                    } elseif {[file exists [file join [amaranth_ooc_entry $key] block.dcp]]} {
                        puts "Amaranth: out-of-context block $module: cache hit ($key)"
                        file copy -force [file join [amaranth_ooc_entry $key] block.dcp] $dcp
                        return
                    } else {
                        puts "Amaranth: out-of-context block $module: cache miss ($key), synthesizing"
                    }
                    create_fileset -srcset $run
                    add_files -fileset $run $sources
                    set_property top $top [get_filesets $run]
                    create_fileset -constrset ${run}_constrs
                    if {[llength $constraints] != 0} {
                        add_files -fileset ${run}_constrs $constraints
                        set_property USED_IN {synthesis out_of_context} [get_files -of_objects [get_filesets ${run}_constrs]]
                    }
                    create_run $run -flow [get_property FLOW [get_runs synth_1]] \
                        -srcset $run -constrset ${run}_constrs
                    set_property -name {STEPS.SYNTH_DESIGN.ARGS.MORE OPTIONS} \
                        -value "-mode out_of_context $opts" -objects [get_runs $run]
                    lappend ooc_pending [list $run $module $top $key $dcp]
                }
                proc amaranth_ooc_processors {} {
                    global env
                    if {[info exists env(NUMBER_OF_PROCESSORS)]} {
                        return $env(NUMBER_OF_PROCESSORS)
                    }
                    if {![catch {exec getconf _NPROCESSORS_ONLN} count]} {
                        return $count
                    }
                    return 0
                }
                proc amaranth_ooc_launch {} {
                    global ooc_jobs ooc_pending ooc_running
                    if {[llength $ooc_pending] == 0} {
                        return
                    }
                    set runs [lmap entry $ooc_pending {lindex $entry 0}]
                    set jobs $ooc_jobs
                    if {$jobs eq ""} {
                        set jobs [llength $runs]
                        set processors [amaranth_ooc_processors]
                        if {[string is integer -strict $processors] && $processors > 0 &&
                                $processors < $jobs} {
                            set jobs $processors
                        }
                    }
                    launch_runs $runs -jobs $jobs
                    lappend ooc_running {*}$ooc_pending
                    set ooc_pending [list]
                }
                proc amaranth_ooc_wait {} {
                    global ooc_cache_dir ooc_running
                    foreach entry $ooc_running {
                        lassign $entry run module top key dcp
                        wait_on_run $run
                        set directory [get_property DIRECTORY [get_runs $run]]
                        if {[get_property PROGRESS [get_runs $run]] ne "100%"} {
                            error "Out-of-context synthesis of $module failed; see $directory/runme.log"
                        }
                        if {[catch {get_property STATS.ELAPSED [get_runs $run]} elapsed]} {
                            set elapsed "unknown time"
                        }
                        puts "Amaranth: out-of-context block $module: synthesized in $elapsed"
                        set run_dcp [file join $directory $top.dcp]
                        if {![file exists $run_dcp]} {
                            error "Out-of-context synthesis of $module did not write $run_dcp"
                        }
                        file copy -force $run_dcp $dcp
                        if {$ooc_cache_dir ne ""} {
                            set entry [amaranth_ooc_entry $key]
                            set temp $entry.[pid].tmp
                            file mkdir $temp
                            file copy -force $dcp [file join $temp block.dcp]
                            set f [open [file join $temp module] w]
                            puts $f $module
                            close $f
                            if {[catch {file rename $temp $entry}]} {
                                file delete -force $temp
                            }
                            puts "Amaranth: out-of-context block $module: stored in cache ($key)"
                        }
                    }
                    set ooc_running [list]
                }
                proc amaranth_ooc_placed {module ref} {
                    set cells [get_cells -quiet -hierarchical -filter "REF_NAME == \"$ref\""]
                    puts "Amaranth: out-of-context block $module: placed into [llength $cells] cells"
                }
                {% for level in ooc.levels %}
                    {% if not loop.first %}
                        amaranth_ooc_wait
                    {% endif %}
                    {% for module in level %}
                        {% set stem = platform._vivado_ooc_stem(name, module) %}
                        amaranth_ooc_block {{module|tcl_quote}} {{ooc.verilog_names[module]|tcl_quote}} \
                            {{ooc.key(platform, module, ooc_synth_opts)}} \
                            {{name}}_ooc_{{stem}}.dcp ooc_{{stem}} \
                            [list {% for file in ooc.synth_sources(platform, name, module) %}{{file|tcl_quote}} {% endfor %}] \
                            [list {% for file in ooc.synth_constraints(platform, name, module) %}{{file|tcl_quote}} {% endfor %}] \
                            {{ooc_synth_opts|tcl_quote}}
                    {% endfor %}
                    amaranth_ooc_launch
                    {% if loop.first %}
                        # Constraints that name cells inside of the blocks find no objects while
                        # the top-level design is synthesized against their stubs; they apply
                        # once the design is linked, which reports them if they still find none.
                        set_msg_config -id {Vivado 12-4739} -new_severity WARNING
                        synth_design -top {{name}} {{get_override("synth_design_opts")}}
                        reset_msg_config -id {Vivado 12-4739} -default_severity
                    {% endif %}
                {% endfor %}
                amaranth_ooc_wait
                # Link the synthesized top-level design with the checkpoints of all blocks at once:
                # each black box cell is resolved by the checkpoint whose top module it
                # instantiates, and the constraint files of the design are applied to the linked
                # design. The constraint set is named, since the runs of the blocks have created
                # constraint sets of their own.
                write_checkpoint -force {{name}}_synth.dcp
                close_design
                read_checkpoint {{name}}_synth.dcp
                {% for module in ooc.fill_order %}
                    read_checkpoint {{name}}_ooc_{{platform._vivado_ooc_stem(name, module)}}.dcp
                {% endfor %}
                link_design -top {{name}} -part {{platform._part}} -constrset $ooc_constrset
                {% for module in ooc.fill_order %}
                    amaranth_ooc_placed {{module|tcl_quote}} {{ooc.verilog_names[module]|tcl_quote}}
                {% endfor %}
                set black_boxes [get_cells -quiet -hierarchical -filter IS_BLACKBOX]
                if {[llength $black_boxes] != 0} {
                    error "Black boxes are left after reading out-of-context checkpoints: $black_boxes"
                }
            {% else %}
            synth_design -top {{name}} {{get_override("synth_design_opts")}}
            {% endif %}
            foreach cell [get_cells -quiet -hier -filter {amaranth.vivado.false_path == "TRUE"}] {
                set_false_path -to $cell
            }
            foreach pin [get_pins -of \
                             [get_cells -quiet -hier -filter {amaranth.vivado.false_path_pre == "TRUE"}] \
                             -filter {REF_PIN_NAME == PRE}] {
                set_false_path -to $pin
            }
            foreach cell [get_cells -quiet -hier -filter {amaranth.vivado.max_delay != ""}] {
                set clock [get_clocks -of_objects \
                    [all_fanin -flat -startpoints_only [get_pin $cell/D]]]
                if {[llength $clock] != 0} {
                    set_max_delay -datapath_only -from $clock \
                        -to [get_cells $cell] [get_property amaranth.vivado.max_delay $cell]
                }
            }
            foreach cell [get_cells -quiet -hier -filter {amaranth.vivado.max_delay_pre != ""}] {
                set_max_delay \
                    -to [get_pins -of [get_cells $cell] -filter {REF_PIN_NAME == PRE}] \
                    [get_property amaranth.vivado.max_delay_pre $cell]
            }
            {{get_override("script_after_synth")|default("# (script_after_synth placeholder)")}}
            report_timing_summary -file {{name}}_timing_synth.rpt
            report_utilization -hierarchical -file {{name}}_utilization_hierarchical_synth.rpt
            report_utilization -file {{name}}_utilization_synth.rpt
            opt_design
            {% if get_override("script_after_opt") is defined %}
            {{get_override("script_after_opt")}}
            {% endif %}
            place_design
            {{get_override("script_after_place")|default("# (script_after_place placeholder)")}}
            report_utilization -hierarchical -file {{name}}_utilization_hierarchical_place.rpt
            report_utilization -file {{name}}_utilization_place.rpt
            report_io -file {{name}}_io.rpt
            report_control_sets -verbose -file {{name}}_control_sets.rpt
            report_clock_utilization -file {{name}}_clock_utilization.rpt
            route_design
            {{get_override("script_after_route")|default("# (script_after_route placeholder)")}}
            {% if get_override_flag("post_route_phys_opt")|default(True) %}
            phys_opt_design
            {% endif %}
            report_timing_summary -no_header -no_detailed_paths
            write_checkpoint -force {{name}}_route.dcp
            report_route_status -file {{name}}_route_status.rpt
            report_drc -file {{name}}_drc.rpt
            report_methodology -file {{name}}_methodology.rpt
            report_timing_summary -datasheet -max_paths 10 -file {{name}}_timing.rpt
            report_power -file {{name}}_power.rpt
            {{get_override("script_before_bitstream")|default("# (script_before_bitstream placeholder)")}}
            write_bitstream -force -bin_file {{name}}.bit
            {{get_override("script_after_bitstream")|default("# (script_after_bitstream placeholder)")}}
            quit
        """,
        "{{name}}.xdc": r"""
            # {{autogenerated}}
            {% for port_name, pin_name, attrs in platform.iter_port_constraints_bits() -%}
                set_property LOC {{pin_name}} [get_ports {{port_name|tcl_quote}}]
                {% for attr_name, attr_value in attrs.items() -%}
                    set_property {{attr_name}} {{attr_value|tcl_quote}} [get_ports {{port_name|tcl_quote}}]
                {% endfor %}
            {% endfor %}
            {% for signal, frequency in platform.iter_signal_clock_constraints() -%}
                create_clock -name {{signal.name|ascii_escape}} -period {{1000000000/frequency}} [get_nets {{signal|hierarchy("/")|tcl_quote}}]
            {% endfor %}
            {% for port, frequency in platform.iter_port_clock_constraints() -%}
                create_clock -name {{port.name|ascii_escape}} -period {{1000000000/frequency}} [get_nets {{port|hierarchy("/")|tcl_quote}}]
            {% endfor %}
            {{get_override("add_constraints")|default("# (add_constraints placeholder)")}}
        """
    }
    _vivado_command_templates = [
        r"""
        {{invoke_tool("vivado")}}
            {{verbose("-verbose")}}
            {{get_override("vivado_opts")|options}}
            -mode batch
            -log {{name}}.log
            -source {{name}}.tcl
        """
    ]

    # ISE toolchain

    _ise_required_tools = [
        "xst",
        "ngdbuild",
        "map",
        "par",
        "bitgen",
    ]
    _ise_file_templates = {
        **TemplatedPlatform.build_script_templates,
        "build_{{name}}.sh": r"""
            # {{autogenerated}}
            set -e{{verbose("x")}}
            if [ -z "$BASH" ] ; then exec /bin/bash "$0" "$@"; fi
            [ -n "${{platform._toolchain_env_var}}" ] && . "${{platform._toolchain_env_var}}"
            {{emit_commands("sh")}}
        """,
        "{{name}}.v": r"""
            /* {{autogenerated}} */
            {{emit_verilog()}}
        """,
        "{{name}}.debug.v": r"""
            /* {{autogenerated}} */
            {{emit_debug_verilog()}}
        """,
        "{{name}}.prj": r"""
            # {{autogenerated}}
            {% for file in platform.iter_files(".vhd", ".vhdl") -%}
                vhdl work {{file}}
            {% endfor %}
            {% for file in platform.iter_files(".v") -%}
                verilog work {{file}}
            {% endfor %}
            verilog work {{name}}.v
        """,
        "{{name}}.xst": r"""
            # {{autogenerated}}
            run
            -ifn {{name}}.prj
            -ofn {{name}}.ngc
            -top {{name}}
            -use_new_parser yes
            -p {{platform.device}}{{platform.package}}-{{platform.speed}}
            {{get_override("script_after_run")|default("# (script_after_run placeholder)")}}
        """,
        "{{name}}.ucf": r"""
            # {{autogenerated}}
            {% for port_name, pin_name, attrs in platform.iter_port_constraints_bits() -%}
                {% set port_name = port_name|replace("[", "<")|replace("]", ">") -%}
                NET "{{port_name}}" LOC={{pin_name}};
                {% for attr_name, attr_value in attrs.items() -%}
                    NET "{{port_name}}" {{attr_name}}={{attr_value}};
                {% endfor %}
            {% endfor %}
            {% for signal, frequency in platform.iter_signal_clock_constraints() -%}
                NET "{{signal|hierarchy("/")}}" TNM_NET="PRD{{signal|hierarchy("/")}}";
                TIMESPEC "TS{{signal|hierarchy("__")}}"=PERIOD "PRD{{signal|hierarchy("/")}}" {{1000000000/frequency}} ns HIGH 50%;
            {% endfor %}
            {% for port, frequency in platform.iter_port_clock_constraints() -%}
                NET "{{port|hierarchy("/")}}" TNM_NET="PRD{{port|hierarchy("/")}}";
                TIMESPEC "TS{{port|hierarchy("__")}}"=PERIOD "PRD{{port|hierarchy("/")}}" {{1000000000/frequency}} ns HIGH 50%;
            {% endfor %}
            {{get_override("add_constraints")|default("# (add_constraints placeholder)")}}
        """
    }
    _ise_command_templates = [
        r"""
        {{invoke_tool("xst")}}
            {{get_override("xst_opts")|options}}
            -ifn {{name}}.xst
        """,
        r"""
        {{invoke_tool("ngdbuild")}}
            {{quiet("-quiet")}}
            {{verbose("-verbose")}}
            {{get_override("ngdbuild_opts")|options}}
            -uc {{name}}.ucf
            {{name}}.ngc
        """,
        r"""
        {{invoke_tool("map")}}
            {{verbose("-detail")}}
            {{get_override("map_opts")|default([])|options}}
            -w
            -o {{name}}_map.ncd
            {{name}}.ngd
            {{name}}.pcf
        """,
        r"""
        {{invoke_tool("par")}}
            {{get_override("par_opts")|default([])|options}}
            -w
            {{name}}_map.ncd
            {{name}}_par.ncd
            {{name}}.pcf
        """,
        r"""
        {{invoke_tool("bitgen")}}
            {{get_override("bitgen_opts")|default(["-g Compress"])|options}}
            -w
            -g Binary:Yes
            {{name}}_par.ncd
            {{name}}.bit
        """
    ]

    # Symbiflow templates

    # symbiflow does not distinguish between speed grades
    # TODO: join with _xray_part
    @property
    def _symbiflow_part(self):
        # drop the trailing speed grade letter(s), if any
        part = re.sub(r"[^\d]+$", "", self._part)
        # drop temp/speed grade letters after family name, if any
        part = re.sub(r"(.{4}\d+t)[il]", r"\1", part)
        return part

    # bitstream device name according to prjxray-db path
    # TODO: join with _xray_family
    @property
    def _symbiflow_bitstream_device(self):
        if self._part.startswith("xc7a"):
            return "artix7"
        elif self._part.startswith("xc7k"):
            return "kintex7"
        elif self._part.startswith("xc7z"):
            return "zynq7"
        elif self._part.startswith("xc7s"):
            return "spartan7"
        else:
            print(f"Unknown bitstream device for part {self._part}")
            raise ValueError

    # device naming according to part_db.yml of f4pga project
    @property
    def _symbiflow_device(self):
        if self._part.startswith("xc7a35") or self._part.startswith("xc7a50"):
            return "xc7a50t_test"
        elif self._part.startswith("xc7a100"):
            return "xc7a100t_test"
        elif self._part.startswith("xc7a200"):
            return "xc7a200t_test"
        else:
            print(f"Unknown symbiflow device for part {self._part}")
            raise ValueError


    _symbiflow_required_tools = [
        "symbiflow_synth",
        "symbiflow_pack",
        "symbiflow_place",
        "symbiflow_route",
        "symbiflow_write_fasm",
        "symbiflow_write_bitstream"
    ]
    _symbiflow_file_templates = {
        **TemplatedPlatform.build_script_templates,
        "{{name}}.v": r"""
            /* {{autogenerated}} */
            {{emit_verilog()}}
        """,
        "{{name}}.debug.v": r"""
            /* {{autogenerated}} */
            {{emit_debug_verilog()}}
        """,
        "{{name}}.pcf": r"""
            # {{autogenerated}}
            {% for port_name, pin_name, attrs in platform.iter_port_constraints_bits() -%}
                set_io {{port_name}} {{pin_name}}
            {% endfor %}
        """,
        "{{name}}.xdc": r"""
            # {{autogenerated}}
            {% for port_name, pin_name, attrs in platform.iter_port_constraints_bits() -%}
                {% for attr_name, attr_value in attrs.items() -%}
                    set_property {{attr_name}} {{attr_value}} [get_ports {{port_name|tcl_quote}} }]
                {% endfor %}
            {% endfor %}
            {{get_override("add_constraints")|default("# (add_constraints placeholder)")}}
        """,
        "{{name}}.sdc": r"""
            # {{autogenerated}}
            {% for signal, frequency in platform.iter_signal_clock_constraints() -%}
                create_clock -period {{1000000000/frequency}} {{signal.name|ascii_escape}}
            {% endfor %}
            {% for port, frequency in platform.iter_port_clock_constraints() -%}
                create_clock -period {{1000000000/frequency}} {{port.name|ascii_escape}}
            {% endfor %}
        """
    }
    _symbiflow_command_templates = [
        r"""
        {{invoke_tool("symbiflow_synth")}}
            -t {{name}}
            -v {% for file in platform.iter_files(".v", ".sv", ".vhd", ".vhdl") -%} {{file}} {% endfor %} {{name}}.v
            -p {{platform._symbiflow_part}}
            -d {{platform._symbiflow_bitstream_device}}
            -x {{name}}.xdc
        """,
        r"""
        {{invoke_tool("symbiflow_pack")}}
            -e {{name}}.eblif
            -d {{platform._symbiflow_device}}
            -s {{name}}.sdc
        """,
        r"""
        {{invoke_tool("symbiflow_place")}}
            -e {{name}}.eblif
            -p {{name}}.pcf
            -n {{name}}.net
            -P {{platform._symbiflow_part}}
            -d {{platform._symbiflow_device}}
            -s {{name}}.sdc
        """,
        r"""
        {{invoke_tool("symbiflow_route")}}
            -e {{name}}.eblif
            -P {{platform._symbiflow_part}}
            -d {{platform._symbiflow_device}}
            -s {{name}}.sdc
            -s {{name}}.sdc
        """,
        r"""
        {{invoke_tool("symbiflow_write_fasm")}}
            -e {{name}}.eblif
            -P {{platform._symbiflow_part}}
            -d {{platform._symbiflow_device}}
        """,
        r"""
        {{invoke_tool("symbiflow_write_bitstream")}}
            -f {{name}}.fasm
            -p {{platform._symbiflow_part}}
            -d {{platform._symbiflow_bitstream_device}}
            -b {{name}}.bit
        """
    ]

    # Yosys NextPNR prjxray templates

    @property
    def _xray_part(self):
        return {
            "xc7a35ticsg324-1L":  "xc7a35tcsg324-1",  # Arty-A7 35t
            "xc7a100ticsg324-1L": "xc7a100tcsg324-1", # Arty-A7 100t
        }.get(self._part, self._part)

    @property
    def _xray_device(self):
        return {
            "xc7a35ti":  "xc7a35t",
            "xc7a100ti": "xc7a100t",
        }.get(self.device, self.device)

    @property
    def _xray_family(self):
        return {
            "xc7a": "artix7",
            "xc7z": "zynq7",
        }[self.device[:4]]

    _xray_required_tools = [
        "yosys",
        "nextpnr-xilinx",
        "fasm2frames",
        "xc7frames2bit"
    ]
    _xray_file_templates = {
        **TemplatedPlatform.build_script_templates,
        "build_{{name}}.sh": r"""
            # {{autogenerated}}
            set -e{{verbose("x")}}
            [ -n "${{platform._toolchain_env_var}}" ] && . "${{platform._toolchain_env_var}}"
            : ${DB_DIR:=/usr/share/nextpnr/prjxray-db}
            : ${CHIPDB_DIR:=/usr/share/nextpnr/xilinx-chipdb}
            {{emit_commands("sh")}}
        """,
        "{{name}}.v": r"""
            /* {{autogenerated}} */
            {{emit_verilog()}}
        """,
        "{{name}}.debug.v": r"""
            /* {{autogenerated}} */
            {{emit_debug_verilog()}}
        """,
        "{{name}}.xdc": r"""
            # {{autogenerated}}
            {% for port_name, pin_name, attrs in platform.iter_port_constraints_bits() -%}
                {% for attr_name, attr_value in attrs.items() -%}
                    set_property {{attr_name}} {{attr_value}} [get_ports {{port_name|tcl_quote}}]
                    set_property LOC {{pin_name}} [get_ports {{port_name|tcl_quote}}]
                {% endfor %}
            {% endfor %}
        """,
    }
    _xray_command_templates = [
        r"""
        {{invoke_tool("yosys")}}
            -p "synth_xilinx -flatten -abc9 -nobram -arch xc7 -top {{name}}; write_json {{name}}.json"
            {% for file in platform.iter_files(".v", ".sv", ".vhd", ".vhdl") -%} {{file}} {% endfor %}
            {{name}}.v
        """,
        r"""
        {{invoke_tool("nextpnr-xilinx")}}
            --chipdb $CHIPDB_DIR/{{platform._xray_device}}.bin
            --xdc {{name}}.xdc
            --json {{name}}.json
            --write {{name}}_routed.json
            --fasm {{name}}.fasm
        """,
        r"""
        {{invoke_tool("fasm2frames")}}
            --part {{platform._xray_part}}
            --db-root $DB_DIR/{{platform._xray_family}} {{name}}.fasm > {{name}}.frames
        """,
        r"""
        {{invoke_tool("xc7frames2bit")}}
            --part_file $DB_DIR/{{platform._xray_family}}/{{platform._xray_part}}/part.yaml
            --part_name {{platform._xray_part}}
            --frm_file {{name}}.frames
            --output_file {{name}}.bit
        """,
    ]

    # Common logic

    def __init__(self, *, toolchain=None):
        super().__init__()

        self._ooc_blocks = {}
        self._ooc_plan   = None
        self._ooc_file_ports = {}

        # Determine device family.
        device = self.device.lower()
        # Remove the prefix.
        if device.startswith("xc"):
            device = device[2:]
        elif device.startswith("xa"):
            device = device[2:]
        elif device.startswith("xqr"):
            device = device[3:]
        elif device.startswith("xq"):
            device = device[2:]
        else:
            raise ValueError(f"Device '{self.device}' is not recognized")
        # Do actual name matching.
        if device.startswith("2vp"):
            self.family = "virtex2p"
        elif device.startswith("2v"):
            self.family = "virtex2"
        elif device.startswith("3sd"):
            self.family = "spartan3adsp"
        elif device.startswith("3s"):
            if device.endswith("a"):
                self.family = "spartan3a"
            elif device.endswith("e"):
                self.family = "spartan3e"
            else:
                self.family = "spartan3"
        elif device.startswith("4v"):
            self.family = "virtex4"
        elif device.startswith("5v"):
            self.family = "virtex5"
        elif device.startswith("6v"):
            self.family = "virtex6"
        elif device.startswith("6s"):
            self.family = "spartan6"
        elif device.startswith("7"):
            self.family = "series7"
        elif device.startswith(("vu", "ku")):
            if device.endswith("p"):
                self.family = "ultrascaleplus"
            else:
                self.family = "ultrascale"
        elif device.startswith(("zu", "u", "k26", "au")):
            self.family = "ultrascaleplus"
        elif device.startswith(("v", "2s")):
            # Match last to avoid conflict with ultrascale.
            # Yes, Spartan 2 is the same thing as Virtex.
            if device.endswith("e"):
                self.family = "virtexe"
            else:
                self.family = "virtex"


        ISE_FAMILIES = {
                "virtex", "virtexe",
                "virtex2", "virtex2p",
                "spartan3", "spartan3e", "spartan3a", "spartan3adsp",
                "virtex4",
                "virtex5",
                "virtex6",
                "spartan6",
        }
        if toolchain is None:
            if self.family in ISE_FAMILIES:
                toolchain = "ISE"
            else:
                toolchain = "Vivado"

        assert toolchain in ("Vivado", "ISE", "Symbiflow", "Xray")
        if toolchain == "Vivado":
            if self.family in ISE_FAMILIES:
                raise ValueError(f"Family '{self.family}' is not supported by the Vivado toolchain, please use ISE instead")
        elif toolchain == "ISE":
            if self.family not in ISE_FAMILIES and self.family != "series7":
                raise ValueError(f"Family '{self.family}' is not supported by the ISE toolchain, please use Vivado instead")
        elif toolchain == "Symbiflow":
            if self.family != "series7":
                raise ValueError(f"Family '{self.family}' is not supported by the Symbiflow toolchain")
        elif toolchain == "Xray":
            if self.family != "series7":
                raise ValueError(f"Family '{self.family}' is not supported by the yosys nextpnr toolchain")

        self.toolchain = toolchain

    @property
    def required_tools(self):
        if self.toolchain == "Vivado":
            return self._vivado_required_tools
        if self.toolchain == "ISE":
            return self._ise_required_tools
        if self.toolchain == "Symbiflow":
            return self._symbiflow_required_tools
        if self.toolchain == "Xray":
            return self._xray_required_tools
        assert False

    @property
    def file_templates(self):
        if self.toolchain == "Vivado":
            templates = dict(self._vivado_file_templates)
            # Blocks defined by the design have names starting with the name of the design; the
            # rest are defined by files, and have no Verilog source generated for them.
            design_prefix = f"{self._design.hierarchy[0]}." if self._design is not None else None
            instantiated = _instance_ports(self._design, set(self._ooc_blocks)) \
                           if self._ooc_blocks else {}
            for index, (module, block) in enumerate(self._ooc_blocks.items()):
                prefix = f"{{{{name}}}}_ooc_{{{{platform._vivado_ooc_stem(name, {index})}}}}"
                if design_prefix is not None and module.startswith(design_prefix):
                    templates[f"{prefix}.v"] = self._vivado_ooc_verilog_template(index)
                if (design_prefix is not None and module.startswith(design_prefix) or
                        module in instantiated or self._vivado_ooc_file_ports(module) is not None):
                    templates[f"{prefix}_stub.v"] = self._vivado_ooc_stub_template(index)
                if block.constraints is not None:
                    templates[f"{prefix}.xdc"] = self._vivado_ooc_xdc_template(index)
            return templates
        if self.toolchain == "ISE":
            return self._ise_file_templates
        if self.toolchain == "Symbiflow":
            return self._symbiflow_file_templates
        if self.toolchain == "Xray":
            return self._xray_file_templates
        assert False

    @property
    def command_templates(self):
        if self.toolchain == "Vivado":
            return self._vivado_command_templates
        if self.toolchain == "ISE":
            return self._ise_command_templates
        if self.toolchain == "Symbiflow":
            return self._symbiflow_command_templates
        if self.toolchain == "Xray":
            return self._xray_command_templates
        assert False

    def add_ooc_block(self, module, *, files=(), constraints=None):
        """Synthesize a module out of context (Vivado toolchain only).

        The module is synthesized on its own, in a synthesis run with ``-mode out_of_context``,
        into a design checkpoint. Each block whose ports are known has a black box stub,
        ``{{name}}_ooc_{{block}}_stub.v``, which declares them: for a block defined by the design,
        or a block defined by files that the design instantiates with :class:`Instance`, the ports
        the design connects; for a block defined by Verilog or SystemVerilog files that only other
        blocks defined by files instantiate, the ports its files declare, read by Yosys with the
        default values of its parameters. The rest of the design, and every block that
        instantiates a block with a stub, is synthesized against the stub, at the same time as the
        block itself. If the ports of a block defined by files cannot be determined (because one
        of its files is a VHDL file, or Yosys cannot read them, for example because they include
        other files), a warning is emitted, the block is synthesized first, and the blocks
        instantiating it are synthesized against its checkpoint.

        Once all synthesis has finished, the synthesized top-level design is written to
        ``{{name}}_synth.dcp`` and linked with the checkpoints of all blocks in one
        ``link_design``, which places each checkpoint into the black box cells of its instances and
        applies the constraint files of the design to the linked design, including the constraints
        that name cells inside of the blocks. The design is then implemented as a whole. Synthesis
        does not optimize across the boundary of a block.

        A block defined by files that the design instantiates must be instantiated without
        parameters, since it is synthesized once with the default values of its parameters, and
        every instance must connect each of its ports with the same direction and width.

        If the ``ooc_cache_dir`` override names a directory, the checkpoint of each block is stored
        there, under a key that covers every input of its synthesis: the Verilog source of the
        block, the files it reads and any other added files they mention by name (such as include
        files), its constraints, the part, the ``synth_design_opts`` override, the keys of the
        blocks it reads the checkpoints of, the stubs of the blocks it reads the stubs of, and the
        version of Vivado. A change inside of a block whose stub is unchanged therefore leaves the
        keys of the blocks that instantiate it unchanged. The ``src`` attributes that Yosys emits
        in Verilog, such as ``(* src = "top.py:12" *)``, are left out of the key, so that a file
        generated by Amaranth keeps its key when an unrelated edit moves the lines of its Python
        source. A later build that finds a checkpoint under the same key uses it instead of running
        synthesis. The Vivado log has a line for each block stating whether its checkpoint was
        found in the cache, and a line stating how long the synthesis of each block that was not
        found took. Entries are never removed from the cache; the directory may be deleted at any
        time.

        For example, to synthesize the submodule ``cpu`` of the design ``top`` out of context:

        .. code::

            platform.add_ooc_block("top.cpu")
            platform.build(Top(), ooc_cache_dir="/var/cache/amaranth-ooc")

        Parameters
        ----------
        module : str
            Name of the module: for a module defined by the design, the name it has in RTLIL
            and in the Verilog emitted without out-of-context blocks; for example ``"top.cpu"``
            for the submodule ``cpu`` of the design ``top``. Vivado cannot synthesize a module
            with such a name on its own, so the module is renamed to ``{{name}}_ooc_{{block}}``,
            for example ``top_ooc_cpu``; the names of its instances do not change. The module may
            also be defined by Verilog or VHDL files added with :meth:`add_file`; in that case,
            those files must be listed in ``files``, and the module keeps its name. A block may
            instantiate other blocks. A block defined by files instantiates another block defined
            by files if its own files mention the module name of the other block outside of
            comments.
        files : iterable of str
            Names of files added with :meth:`add_file` that are used only by this block. They
            are read by the synthesis of this block and not by the synthesis of the rest of the
            design. Of the other Verilog and VHDL files added with :meth:`add_file`, the synthesis
            of a block reads those that define a module, package, or entity the block needs: one
            instantiated by the part of the design in the block, or named by a file the block
            reads, transitively. A file in which no such definition can be found is read by the
            synthesis of every block.
        constraints : str or None
            XDC constraints for the synthesis of this block, such as ``create_clock`` commands
            for its clock inputs. These constraints are not used in the implementation of the
            design.
        """
        if self.toolchain != "Vivado":
            raise NotImplementedError(f"Out-of-context synthesis is not supported by the "
                                      f"{self.toolchain} toolchain")
        if not isinstance(module, str) or not module:
            raise TypeError(f"Module name must be a non-empty string, not {module!r}")
        if re.search(r"\s", module):
            raise ValueError(f"Module name {module!r} must not contain whitespace")
        if module in self._ooc_blocks:
            raise ValueError(f"Module {module!r} is already an out-of-context block")
        if isinstance(files, str):
            raise TypeError(f"Files must be an iterable of strings, not {files!r}")
        files = list(files)
        for filename in files:
            if not isinstance(filename, str):
                raise TypeError(f"File name must be a string, not {filename!r}")
        if constraints is not None and not isinstance(constraints, str):
            raise TypeError(f"Constraints must be a string or None, not {constraints!r}")
        self._ooc_blocks[module] = _OOCBlock(module, files, constraints)

    def _vivado_ooc_plan(self, rtlil_text, name):
        # Splitting the design runs Yosys once per block; do it once per build, no matter how
        # many templates use the result.
        if self._ooc_plan is None or self._ooc_plan[:2] != (rtlil_text, name):
            self._ooc_plan = (rtlil_text, name, _VivadoOOCPlan(self, rtlil_text, name))
        return self._ooc_plan[2]

    def _vivado_ooc_file_ports(self, module):
        # The ports declared by the files of a block defined by files, or None if they cannot be
        # determined: if any of the files is not Verilog or SystemVerilog, or Yosys cannot read
        # them (for example, because they include other files). Yosys runs once per distinct set
        # of files.
        files = [(filename, self.extra_files[filename])
                 for filename in self._ooc_blocks[module].files]
        if not files or not all(filename.endswith((".v", ".sv")) for filename, _ in files):
            return None
        files = [(filename, text if isinstance(text, str) else text.decode("utf-8"))
                 for filename, text in files]
        cache_key = (module, tuple(files))
        if cache_key not in self._ooc_file_ports:
            self._ooc_file_ports[cache_key] = _verilog_file_ports(module, files)
        return self._ooc_file_ports[cache_key]

    def _vivado_ooc_stem(self, name, module):
        # The part of the file and run names that identifies a block. `module` is either the name
        # of the block or its index.
        if isinstance(module, int):
            module = list(self._ooc_blocks)[module]
        if module.startswith(f"{name}."):
            module = module[len(name) + 1:]
        return "".join(char if re.match(r"[A-Za-z0-9_]", char) else f"_{ord(char):02x}_"
                       for char in module)

    def _vivado_ooc_verilog_template(self, index):
        return (f"/* {{{{autogenerated}}}} */\n"
                f"{{{{platform._vivado_ooc_plan(emit_rtlil(), name)"
                f".verilog[platform._vivado_ooc_module({index})]}}}}")

    def _vivado_ooc_stub_template(self, index):
        return (f"/* {{{{autogenerated}}}} */\n"
                f"{{{{platform._vivado_ooc_plan(emit_rtlil(), name)"
                f".stubs[platform._vivado_ooc_module({index})]}}}}")

    def _vivado_ooc_xdc_template(self, index):
        return (f"# {{{{autogenerated}}}}\n"
                f"{{{{platform._ooc_blocks[platform._vivado_ooc_module({index})].constraints}}}}")

    def _vivado_ooc_module(self, index):
        return list(self._ooc_blocks)[index]

    def create_missing_domain(self, name):
        # Xilinx devices have a global write enable (GWE) signal that asserted during configuration
        # and deasserted once it ends. Because it is an asynchronous signal (GWE is driven by logic
        # synchronous to configuration clock, which is not used by most designs), even though it is
        # a low-skew global network, its deassertion may violate a setup/hold constraint with
        # relation to a user clock. The recommended solution is to use a BUFGCE driven by the EOS
        # signal (if available). For details, see:
        #   * https://www.xilinx.com/support/answers/44174.html
        #   * https://www.xilinx.com/support/documentation/white_papers/wp272.pdf

        STARTUP_PRIMITIVE = {
                "spartan6": "STARTUP_SPARTAN6",
                "virtex4": "STARTUP_VIRTEX4",
                "virtex5": "STARTUP_VIRTEX5",
                "virtex6": "STARTUP_VIRTEX6",
                "series7": "STARTUPE2",
                "ultrascale": "STARTUPE3",
                "ultrascaleplus": "STARTUPE3",
        }

        if self.family not in STARTUP_PRIMITIVE or not self.vendor_toolchain:
            # Spartan 3 and before lacks a STARTUP primitive with EOS output; use a simple ResetSynchronizer
            # in that case, as is the default.
            # Symbiflow does not support the STARTUPE2 primitive.
            return super().create_missing_domain(name)

        if name == "sync" and self.default_clk is not None:
            m = Module()

            clk_io = self.request(self.default_clk, dir="-")
            m.submodules.clk_buf = clk_buf = io.Buffer("i", clk_io)
            clk_i = clk_buf.i
            if self.default_rst is not None:
                rst_io = self.request(self.default_rst, dir="-")
                m.submodules.rst_buf = rst_buf = io.Buffer("i", rst_io)
                rst_i = rst_buf.i

            ready = Signal()
            m.submodules += Instance(STARTUP_PRIMITIVE[self.family], o_EOS=ready)
            m.domains += ClockDomain("sync", reset_less=self.default_rst is None)
            if self.toolchain != "Vivado":
                m.submodules += Instance("BUFGCE", i_CE=ready, i_I=clk_i, o_O=ClockSignal("sync"))
            elif self.family == "series7":
                # Actually use BUFGCTRL configured as BUFGCE, since using BUFGCE causes
                # sim/synth mismatches with Vivado 2019.2, and the suggested workaround
                # (SIM_DEVICE parameter) breaks Vivado 2017.4.
                m.submodules += Instance("BUFGCTRL",
                    p_SIM_DEVICE="7SERIES",
                    i_I0=clk_i,   i_S0=C(1, 1), i_CE0=ready,   i_IGNORE0=C(0, 1),
                    i_I1=C(1, 1), i_S1=C(0, 1), i_CE1=C(0, 1), i_IGNORE1=C(1, 1),
                    o_O=ClockSignal("sync")
                )
            else:
                m.submodules += Instance("BUFGCE",
                    p_SIM_DEVICE="ULTRASCALE",
                    i_CE=ready,
                    i_I=clk_i,
                    o_O=ClockSignal("sync")
                )
            if self.default_rst is not None:
                m.submodules.reset_sync = ResetSynchronizer(rst_i, domain="sync")
            return m

    def add_clock_constraint(self, clock, period=None, frequency=None):
        # TODO(amaranth-0.7): remove frequency argument
        super().add_clock_constraint(clock, period, frequency)
        if not isinstance(clock, IOPort):
            clock.attrs["keep"] = "TRUE"

    def get_io_buffer(self, buffer):
        if isinstance(buffer, io.Buffer):
            result = IOBuffer(buffer.direction, buffer.port)
        elif isinstance(buffer, io.FFBuffer):
            result = FFBuffer(buffer.direction, buffer.port,
                              i_domain=buffer.i_domain,
                              o_domain=buffer.o_domain)
        elif isinstance(buffer, io.DDRBuffer):
            if self.family in ("virtex2", "virtex2p", "spartan3"):
                result = DDRBufferVirtex2(buffer.direction, buffer.port,
                                          i_domain=buffer.i_domain,
                                          o_domain=buffer.o_domain)
            elif self.family in ("spartan3e", "spartan3a", "spartan3adsp", "spartan6"):
                result = DDRBufferSpartan3E(buffer.direction, buffer.port,
                                            i_domain=buffer.i_domain,
                                            o_domain=buffer.o_domain)
            elif self.family in ("virtex4", "virtex5", "virtex6", "series7"):
                result = DDRBufferVirtex4(buffer.direction, buffer.port,
                                          i_domain=buffer.i_domain,
                                          o_domain=buffer.o_domain)
            elif self.family in ("ultrascale", "ultrascaleplus"):
                result = DDRBufferUltrascale(buffer.direction, buffer.port,
                                             i_domain=buffer.i_domain,
                                             o_domain=buffer.o_domain)
            else:
                raise TypeError(f"Family {self.family} doesn't implement DDR buffers")
        else:
            raise TypeError(f"Unsupported buffer type {buffer!r}") # :nocov:
        if buffer.direction is not io.Direction.Output:
            result.i = buffer.i
        if buffer.direction is not io.Direction.Input:
            result.o = buffer.o
            result.oe = buffer.oe
        return result

    # The synchronizer implementations below apply two separate but related timing constraints.
    #
    # First, the ASYNC_REG attribute prevents inference of shift registers from synchronizer FFs,
    # and constraints the FFs to be placed as close as possible, ideally in one CLB. This attribute
    # only affects the synchronizer FFs themselves.
    #
    # Second, for Vivado only, the amaranth.vivado.false_path or amaranth.vivado.max_delay attribute
    # affects the path into the synchronizer. If maximum input delay is specified, a datapath-only
    # maximum delay constraint is applied, limiting routing delay (and therefore skew) at
    # the synchronizer input.  Otherwise, a false path constraint is used to omit the input path
    # from the timing analysis.

    def get_ff_sync(self, ff_sync):
        m = Module()
        flops = [Signal(ff_sync.i.shape(), name=f"stage{index}",
                        init=ff_sync._init, reset_less=ff_sync._reset_less,
                        attrs={"ASYNC_REG": "TRUE"})
                 for index in range(ff_sync._stages)]
        if self.toolchain == "Vivado":
            if ff_sync._max_input_delay is None:
                Value.cast(flops[0]).attrs["amaranth.vivado.false_path"] = "TRUE"
            else:
                Value.cast(flops[0]).attrs["amaranth.vivado.max_delay"] = str(ff_sync._max_input_delay * 1e9)
        elif ff_sync._max_input_delay is not None:
            raise NotImplementedError("Platform '{}' does not support constraining input delay "
                                      "for FFSynchronizer"
                                      .format(type(self).__qualname__))
        for i, o in zip((ff_sync.i, *flops), flops):
            m.d[ff_sync._o_domain] += o.eq(i)
        m.d.comb += ff_sync.o.eq(flops[-1])
        return m


    def get_async_ff_sync(self, async_ff_sync):
        m = Module()
        m.submodules += RequirePosedge(async_ff_sync._o_domain)
        m.domains += ClockDomain("async_ff", async_reset=True, local=True)
        # Instantiate a chain of async_ff_sync._stages FDPEs with all
        # their PRE pins connected to either async_ff_sync.i or
        # ~async_ff_sync.i. The D of the first FDPE in the chain is
        # connected to GND.
        flops_q = Signal(async_ff_sync._stages, reset_less=True)
        flops_d = Signal(async_ff_sync._stages, reset_less=True)
        flops_pre = Signal(reset_less=True)
        for i in range(async_ff_sync._stages):
            flop = Instance("FDPE", p_INIT=Const(1), o_Q=flops_q[i],
                            i_C=ClockSignal(async_ff_sync._o_domain),
                            i_CE=Const(1), i_PRE=flops_pre, i_D=flops_d[i],
                            a_ASYNC_REG="TRUE")
            m.submodules[f"stage{i}"] = flop
            if self.toolchain == "Vivado":
                if async_ff_sync._max_input_delay is None:
                    # This attribute should be used with a constraint of the form
                    #
                    # set_false_path -to [ \
                    #   get_pins -of [get_cells -hier -filter {amaranth.vivado.false_path_pre == "TRUE"}] \
                    #     -filter { REF_PIN_NAME == PRE } ]
                    #
                    flop.attrs["amaranth.vivado.false_path_pre"] = "TRUE"
                else:
                    # This attributed should be used with a constraint of the form
                    #
                    # set_max_delay -to [ \
                    #   get_pins -of [get_cells -hier -filter {amaranth.vivado.max_delay_pre == "3.0"}] \
                    #     -filter { REF_PIN_NAME == PRE } ] \
                    #   3.0
                    #
                    # A different constraint must be added for each different _max_input_delay value
                    # used. The same value should be used in the second parameter of set_max_delay
                    # and in the -filter.
                    flop.attrs["amaranth.vivado.max_delay_pre"] = str(async_ff_sync._max_input_delay * 1e9)
            elif async_ff_sync._max_input_delay is not None:
                raise NotImplementedError("Platform '{}' does not support constraining input delay "
                                          "for AsyncFFSynchronizer"
                                          .format(type(self).__qualname__))

        for i, o in zip((0, *flops_q), flops_d):
            m.d.comb += o.eq(i)

        if async_ff_sync._edge == "pos":
            m.d.comb += flops_pre.eq(async_ff_sync.i)
        else:
            m.d.comb += flops_pre.eq(~async_ff_sync.i)

        m.d.comb += async_ff_sync.o.eq(flops_q[-1])

        return m
