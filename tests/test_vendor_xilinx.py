import re

from amaranth.hdl import *
from amaranth.build import *
from amaranth.lib import io
from amaranth.vendor import XilinxPlatform

from .utils import *


class MockXilinxPlatform(XilinxPlatform):
    device      = "xc7a35t"
    package     = "csg324"
    speed       = "1"
    default_clk = "clk"
    resources   = [
        Resource("clk", 0, Pins("E3", dir="i"), Clock(Period(MHz=100)), Attrs(IOSTANDARD="LVCMOS33")),
        Resource("led", 0, Pins("H5", dir="o"), Attrs(IOSTANDARD="LVCMOS33")),
    ]
    connectors  = []


class Counter(Elaboratable):
    def __init__(self, step=1, width=8):
        self.step = step
        self.o    = Signal(width)

    def elaborate(self, platform):
        m = Module()
        m.d.sync += self.o.eq(self.o + self.step)
        return m


class Outer(Elaboratable):
    def __init__(self, inner_step=1, inner_width=8):
        self.inner_step  = inner_step
        self.inner_width = inner_width
        self.o = Signal(8)

    def elaborate(self, platform):
        m = Module()
        m.submodules.inner = inner = Counter(self.inner_step, self.inner_width)
        hand = Signal(8)
        m.submodules.hand = Instance("handmade",
            i_clk=ClockSignal(),
            i_a=inner.o[:8],
            o_y=hand,
        )
        m.d.sync += self.o.eq(hand)
        return m


class Top(Elaboratable):
    def __init__(self, inner_step=1, other_step=1, inner_width=8):
        self.inner_step  = inner_step
        self.other_step  = other_step
        self.inner_width = inner_width

    def elaborate(self, platform):
        m = Module()
        m.submodules.outer = outer = Outer(self.inner_step, self.inner_width)
        m.submodules.other = other = Counter(self.other_step)
        m.submodules.led = led = io.Buffer("o", platform.request("led", 0, dir="-"))
        m.d.comb += led.o.eq(outer.o[7] ^ other.o[7])
        return m


HANDMADE_V = """
module handmade(input clk, input [7:0] a, output reg [7:0] y);
    always @(posedge clk) y <= a ^ 8'h5a;
endmodule
"""


HANDMADE_NESTED_V = """
// This module wraps `leaf`.
module handmade(input clk, input [7:0] a, output [7:0] y);
    leaf u_leaf(.clk(clk), .a(a), .y(y));
endmodule
"""

HANDMADE_COMMENT_V = """
// This module could instantiate `leaf`, but does not.
module handmade(input clk, input [7:0] a, output reg [7:0] y);
    /* leaf u_leaf(.clk(clk), .a(a), .y(y)); */
    always @(posedge clk) y <= a;
endmodule
"""

LEAF_V = """
module leaf(input clk, input [7:0] a, output reg [7:0] y);
    always @(posedge clk) y <= a ^ 8'h5a;
endmodule
"""


class XilinxOOCTestCase(FHDLTestCase):
    def platform(self, *, blocks=(("top.outer", {}),), toolchain="Vivado"):
        platform = MockXilinxPlatform(toolchain=toolchain)
        platform.add_file("handmade.v", HANDMADE_V)
        for module, kwargs in blocks:
            platform.add_ooc_block(module, **kwargs)
        return platform

    def prepare(self, platform=None, elaboratable=None, **kwargs):
        if platform is None:
            platform = self.platform()
        if elaboratable is None:
            elaboratable = Top()
        return platform.prepare(elaboratable, **kwargs)

    def key(self, plan, module):
        matches = re.findall(
            r"amaranth_ooc_block " + re.escape(f'"{module}"') + r' "[^"]+" \\\s+([0-9a-f]{64}) ',
            plan.files["top.tcl"])
        self.assertEqual(len(matches), 1)
        return matches[0]

    def test_no_blocks(self):
        plan = self.prepare(self.platform(blocks=()))
        self.assertNotIn("amaranth_ooc", plan.files["top.tcl"])
        self.assertNotIn("read_checkpoint", plan.files["top.tcl"])
        self.assertIn("module \\top.outer ", plan.files["top.v"])
        self.assertFalse(any("_ooc_" in filename for filename in plan.files))

    def test_split(self):
        plan = self.prepare()
        self.assertIn("top_ooc_outer.v", plan.files)
        self.assertNotIn("module \\top.outer ", plan.files["top.v"])
        self.assertNotIn("module top_ooc_outer(", plan.files["top.v"])
        self.assertNotIn("module \\top.outer.inner ", plan.files["top.v"])
        self.assertIn("  top_ooc_outer outer (", plan.files["top.v"])
        self.assertIn("module \\top.other ", plan.files["top.v"])
        self.assertIn("module top_ooc_outer(", plan.files["top_ooc_outer.v"])
        self.assertIn("module \\top.outer.inner ", plan.files["top_ooc_outer.v"])
        self.assertNotIn("module \\top.other ", plan.files["top_ooc_outer.v"])
        tcl = plan.files["top.tcl"]
        self.assertIn('add_files "handmade.v"\n', tcl)
        self.assertRegex(tcl,
            r'amaranth_ooc_block "top.outer" "top_ooc_outer" \\\s+[0-9a-f]{64} \\\s+'
            r'top_ooc_outer.dcp ooc_outer \\\s+'
            r'\[list "handmade.v" "top_ooc_outer.v" \] \\\s+'
            r'\[list \] \\\s+'
            r'""\n')
        # The top-level design is synthesized against the stub of the block while the block is
        # synthesized, and is linked with the checkpoint of the block afterwards.
        self.assertEqual(plan.files["top_ooc_outer_stub.v"].split("\n", 1)[1],
            "(* black_box *)\n"
            "module top_ooc_outer(clk, o);\n"
            "  input clk;\n"
            "  output [7:0] o;\n"
            "endmodule\n")
        self.assertNotIn("amaranth_ooc_wait\n", tcl[:tcl.index("synth_design -top top")])
        self.assertNotIn("read_checkpoint -cell", tcl)
        steps = [
            "add_files top.v\n",
            "add_files top_ooc_outer_stub.v\n",
            "read_xdc top.xdc\n",
            "set ooc_constrset [current_fileset -constrset]\n",
            'amaranth_ooc_block "top.outer"',
            "amaranth_ooc_launch\n",
            "set_msg_config -id {Vivado 12-4739} -new_severity WARNING\n",
            "synth_design -top top \n",
            "reset_msg_config -id {Vivado 12-4739} -default_severity\n",
            "amaranth_ooc_wait\n",
            "write_checkpoint -force top_synth.dcp\n",
            "close_design\n",
            "read_checkpoint top_synth.dcp\n",
            "read_checkpoint top_ooc_outer.dcp\n",
            "link_design -top top -part xc7a35tcsg324-1 -constrset $ooc_constrset\n",
            'amaranth_ooc_placed "top.outer" "top_ooc_outer"\n',
            "IS_BLACKBOX]\n",
            "amaranth.vivado.false_path ==",
            "(script_after_synth placeholder)",
        ]
        position = 0
        for step in steps:
            position = tcl.index(step, position) + len(step)
        # The constraint files of the project are applied by `link_design`, not read again.
        self.assertEqual(tcl.count("read_xdc top.xdc\n"), 1)
        # The time each block took to synthesize is logged next to the cache lines.
        self.assertIn('puts "Amaranth: out-of-context block $module: synthesized in $elapsed"\n',
                      tcl)

    def test_nested(self):
        plan = self.prepare(self.platform(blocks=[
            ("top.outer", {}),
            ("top.outer.inner", {}),
        ]))
        self.assertIn("module top_ooc_outer(", plan.files["top_ooc_outer.v"])
        self.assertIn("  top_ooc_outer_2e_inner inner (", plan.files["top_ooc_outer.v"])
        self.assertNotIn("module top_ooc_outer_2e_inner(", plan.files["top_ooc_outer.v"])
        self.assertNotIn("module \\top.outer.inner ", plan.files["top_ooc_outer.v"])
        self.assertIn("module top_ooc_outer_2e_inner(",
                      plan.files["top_ooc_outer_2e_inner.v"])
        self.assertIn("module top_ooc_outer_2e_inner(", plan.files["top_ooc_outer_2e_inner_stub.v"])
        tcl = plan.files["top.tcl"]
        # Both blocks are synthesized at once, the outer one against the stub of the inner one.
        self.assertEqual(self.sources(plan, "top.outer"),
                         ["handmade.v", "top_ooc_outer.v", "top_ooc_outer_2e_inner_stub.v"])
        self.assertEqual(tcl.count("amaranth_ooc_launch\n"), 1)
        self.assertLess(tcl.index('amaranth_ooc_block "top.outer.inner"'),
                        tcl.index("amaranth_ooc_launch\n"))
        self.assertNotIn("add_files top_ooc_outer_2e_inner_stub.v\n", tcl)
        # Both checkpoints are linked with the top-level design at once.
        link = tcl.index("link_design ")
        self.assertLess(tcl.index("read_checkpoint top_ooc_outer.dcp\n"), link)
        self.assertLess(tcl.index("read_checkpoint top_ooc_outer_2e_inner.dcp\n"), link)
        self.assertLess(link, tcl.index('amaranth_ooc_placed "top.outer.inner" '))

    def test_file_block(self):
        plan = self.prepare(self.platform(blocks=[
            ("top.outer", {}),
            ("handmade", {"files": ["handmade.v"]}),
        ]))
        tcl = plan.files["top.tcl"]
        self.assertNotIn('add_files "handmade.v"\n', tcl)
        self.assertRegex(tcl,
            r'amaranth_ooc_block "handmade" "handmade" \\\s+[0-9a-f]{64} \\\s+'
            r'top_ooc_handmade.dcp ooc_handmade \\\s+'
            r'\[list "handmade.v" \] \\')
        self.assertNotIn("top_ooc_handmade.v", plan.files)
        self.assertEqual(self.sources(plan, "top.outer"),
                         ["top_ooc_outer.v", "top_ooc_handmade_stub.v"])
        # The stub of a block defined by files declares the ports the design connects.
        self.assertEqual(plan.files["top_ooc_handmade_stub.v"].split("\n", 1)[1],
            "(* black_box *)\n"
            "module handmade(clk, a, y);\n"
            "  input clk;\n"
            "  input [7:0] a;\n"
            "  output [7:0] y;\n"
            "endmodule\n")

    def nested_file_platform(self, handmade=HANDMADE_NESTED_V, leaf=LEAF_V):
        platform = self.platform(blocks=[
            ("top.outer", {}),
            ("handmade", {"files": ["handmade.v"]}),
            ("leaf", {"files": ["leaf.v"]}),
        ])
        platform.extra_files["handmade.v"] = handmade
        platform.add_file("leaf.v", leaf)
        return platform

    def test_nested_file_block(self):
        plan = self.prepare(self.nested_file_platform())
        tcl = plan.files["top.tcl"]
        self.assertNotIn('add_files "leaf.v"\n', tcl)
        self.assertRegex(tcl,
            r'amaranth_ooc_block "leaf" "leaf" \\\s+[0-9a-f]{64} \\\s+'
            r'top_ooc_leaf.dcp ooc_leaf \\\s+'
            r'\[list "leaf.v" \] \\')
        self.assertRegex(tcl,
            r'amaranth_ooc_block "handmade" "handmade" \\\s+[0-9a-f]{64} \\\s+'
            r'top_ooc_handmade.dcp ooc_handmade \\\s+'
            r'\[list "handmade.v" "top_ooc_leaf_stub.v" \] \\')
        # The design does not instantiate `leaf`, so its stub declares the ports its own file
        # declares, and `handmade` is synthesized against that stub, at the same time as `leaf`.
        self.assertEqual(plan.files["top_ooc_leaf_stub.v"].split("\n", 1)[1],
            "(* black_box *)\n"
            "module leaf(clk, a, y);\n"
            "  input clk;\n"
            "  input [7:0] a;\n"
            "  output [7:0] y;\n"
            "endmodule\n")
        self.assertIn("top_ooc_handmade_stub.v", plan.files)
        self.assertNotIn("add_files top_ooc_leaf_stub.v\n", tcl)
        self.assertEqual(tcl.count("amaranth_ooc_launch\n"), 1)
        steps = [
            'amaranth_ooc_block "top.outer"',
            'amaranth_ooc_block "handmade"',
            'amaranth_ooc_block "leaf"',
            "amaranth_ooc_launch\n",
            "synth_design -top top \n",
            "amaranth_ooc_wait\n",
            'amaranth_ooc_placed "top.outer" ',
            'amaranth_ooc_placed "handmade" ',
            'amaranth_ooc_placed "leaf" ',
        ]
        position = 0
        for step in steps:
            position = tcl.index(step, position) + len(step)

    def test_nested_file_block_no_stub(self):
        # When the ports of a block defined by files cannot be determined, the block
        # instantiating it is synthesized against its checkpoint, after it.
        platform = self.nested_file_platform(leaf='`include "missing.vh"\n' + LEAF_V)
        with self.assertWarnsRegex(UserWarning,
                r"^The ports of out-of-context block 'leaf' cannot be determined from its "
                r"files, so the blocks instantiating it are synthesized after it, against its "
                r"checkpoint$"):
            plan = self.prepare(platform)
        tcl = plan.files["top.tcl"]
        self.assertNotIn("top_ooc_leaf_stub.v", plan.files)
        self.assertRegex(tcl,
            r'amaranth_ooc_block "handmade" "handmade" \\\s+[0-9a-f]{64} \\\s+'
            r'top_ooc_handmade.dcp ooc_handmade \\\s+'
            r'\[list "handmade.v" "top_ooc_leaf.dcp" \] \\')
        steps = [
            'amaranth_ooc_block "leaf"',
            "amaranth_ooc_launch\n",
            "synth_design -top top \n",
            "amaranth_ooc_wait\n",
            'amaranth_ooc_block "handmade"',
            "amaranth_ooc_launch\n",
            "amaranth_ooc_wait\n",
            'amaranth_ooc_placed "handmade" ',
            'amaranth_ooc_placed "leaf" ',
        ]
        position = 0
        for step in steps:
            position = tcl.index(step, position) + len(step)

    def test_verilog_file_ports(self):
        from amaranth.vendor._xilinx import _verilog_file_ports
        self.assertEqual(_verilog_file_ports("m", [("m.sv", """
            module other(input b); endmodule
            module m #(parameter W = 4) (input clk, input [W-1:0] a, output logic [3:8] y,
                                         inout [11:10] z);
                sub u_sub(.a(a));
            endmodule
        """)]), [
            ("clk", "input",  1, 0,  False),
            ("a",   "input",  4, 0,  False),
            ("y",   "output", 6, 3,  True),
            ("z",   "inout",  2, 10, False),
        ])
        self.assertIsNone(_verilog_file_ports("missing", [("m.v", "module m(); endmodule")]))
        self.assertIsNone(_verilog_file_ports("m", [("m.v", "module m(; endmodule")]))

    def test_nested_file_block_comment(self):
        # A module name mentioned only in a comment is not an instance.
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'leaf' is not instantiated in the design$"):
            self.prepare(self.nested_file_platform(handmade=HANDMADE_COMMENT_V))

    def test_nested_file_block_key(self):
        reference = self.prepare(self.nested_file_platform())
        changed = self.prepare(self.nested_file_platform(leaf=LEAF_V + "// changed\n"))
        self.assertNotEqual(self.key(changed, "leaf"), self.key(reference, "leaf"))
        # `handmade` reads the stub of `leaf`, and `top.outer` the stub of `handmade`.
        self.assertEqual(self.key(changed, "handmade"), self.key(reference, "handmade"))
        self.assertEqual(self.key(changed, "top.outer"), self.key(reference, "top.outer"))
        # A change to the ports of `leaf` changes its stub.
        ports = self.prepare(self.nested_file_platform(
            leaf=LEAF_V.replace("input clk,", "input clk, input en,")))
        self.assertNotEqual(self.key(ports, "handmade"), self.key(reference, "handmade"))
        self.assertEqual(self.key(ports, "top.outer"), self.key(reference, "top.outer"))

    def test_nested_file_block_src_attrs(self):
        # A module name in a `src` attribute, such as the name of the Python file that generated
        # the Verilog file, is not an instance.
        plan = self.prepare(self.nested_file_platform(
            leaf='(* src = "/work/handmade.py:12" *)\n' + LEAF_V))
        self.assertEqual(self.sources(plan, "leaf"), ["leaf.v"])
        self.assertEqual(self.sources(plan, "handmade"), ["handmade.v", "top_ooc_leaf_stub.v"])

    def test_wrong_nested_file_block_cycle(self):
        platform = self.nested_file_platform(
            leaf=LEAF_V.replace("always @(posedge clk) y <= a ^ 8'h5a;",
                                "handmade u_back(.clk(clk), .a(a), .y(y));"))
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context blocks instantiate each other: "
                r"'handmade' -> 'leaf' -> 'handmade'$"):
            self.prepare(platform)

    def test_reread_constraints(self):
        platform = self.platform()
        platform.add_file("extra.xdc", "set_false_path -to [get_cells outer/inner/o_reg*]")
        tcl = self.prepare(platform).files["top.tcl"]
        # The constraint files are read into the project once, and `link_design` applies them
        # to the linked design, in which the cells inside of the blocks exist.
        link = tcl.index("link_design ")
        self.assertIn('read_xdc top.xdc\nread_xdc "extra.xdc"\n', tcl[:link])
        self.assertNotIn("read_xdc", tcl[link:])

    def test_stub_identifiers(self):
        from amaranth.vendor._xilinx import _verilog_stub
        self.assertEqual(_verilog_stub("m", [
                ("a", "input", 1, 0, False),
                ("b$1", "output", 4, 2, False),
                ("c.d", "inout", 3, 0, True),
                ("output", "input", 2, 0, False),
            ]),
            "(* black_box *)\n"
            "module m(a, \\b$1 , \\c.d , \\output );\n"
            "  input a;\n"
            "  output [5:2] \\b$1 ;\n"
            "  inout [0:2] \\c.d ;\n"
            "  input [1:0] \\output ;\n"
            "endmodule\n")

    def test_wrong_instance_parameters(self):
        class WithParameters(Top):
            def elaborate(self, platform):
                m = super().elaborate(platform)
                m.submodules.param = Instance("handmade", p_WIDTH=8, i_clk=ClockSignal())
                return m
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'handmade' is instantiated with parameters, which "
                r"out-of-context synthesis cannot apply$"):
            self.prepare(self.platform(blocks=[("handmade", {"files": ["handmade.v"]})]),
                         elaboratable=WithParameters())

    def test_wrong_instance_ports(self):
        class Narrow(Top):
            def elaborate(self, platform):
                m = super().elaborate(platform)
                m.submodules.narrow = Instance("handmade", i_a=Signal(4))
                return m
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'handmade' is instantiated with different directions "
                r"or widths of port 'a'$"):
            self.prepare(self.platform(blocks=[("handmade", {"files": ["handmade.v"]})]),
                         elaboratable=Narrow())

    def test_constraints(self):
        plan = self.prepare(self.platform(blocks=[
            ("top.outer", {"constraints": "create_clock -period 10 [get_ports clk]"}),
        ]))
        self.assertIn("create_clock -period 10 [get_ports clk]",
                      plan.files["top_ooc_outer.xdc"])
        self.assertIn('[list "top_ooc_outer.xdc" ]', plan.files["top.tcl"])

    def test_cache_dir(self):
        plan = self.prepare(ooc_cache_dir="/cache/dir", ooc_jobs="2")
        tcl = plan.files["top.tcl"]
        self.assertIn('set ooc_cache_dir "/cache/dir"\n', tcl)
        self.assertIn('set ooc_jobs "2"\n', tcl)
        # Without the override, at most as many runs as there are processors execute at once.
        tcl = self.prepare().files["top.tcl"]
        self.assertIn('set ooc_jobs ""\n', tcl)
        self.assertIn("exec getconf _NPROCESSORS_ONLN", tcl)
        self.assertIn("set jobs $processors\n", tcl)

    def test_synth_design_opts(self):
        plan = self.prepare(synth_design_opts="-flatten_hierarchy none")
        self.assertRegex(plan.files["top.tcl"],
            r'amaranth_ooc_block "top.outer" (.+\n){5}\s+"-flatten_hierarchy none"\n')

    def test_key(self):
        reference = self.key(self.prepare(), "top.outer")
        # Unchanged inputs.
        self.assertEqual(self.key(self.prepare(), "top.outer"), reference)
        # A change outside of the block.
        self.assertEqual(self.key(self.prepare(elaboratable=Top(other_step=2)), "top.outer"),
                         reference)
        # A change inside of the block.
        self.assertNotEqual(self.key(self.prepare(elaboratable=Top(inner_step=2)), "top.outer"),
                            reference)
        # A change in the options of synthesis.
        self.assertNotEqual(self.key(self.prepare(synth_design_opts="-flatten_hierarchy none"),
                                     "top.outer"),
                            reference)
        # A change in a file read by the synthesis of the block.
        platform = self.platform()
        platform.extra_files["handmade.v"] += "// changed\n"
        self.assertNotEqual(self.key(self.prepare(platform), "top.outer"), reference)
        # A file that the block does not need.
        platform = self.platform()
        platform.add_file("extra.v", "module extra(); endmodule")
        self.assertEqual(self.key(self.prepare(platform), "top.outer"), reference)

    def sources(self, plan, module):
        matches = re.findall(
            r"amaranth_ooc_block " + re.escape(f'"{module}"') + r' .*\n.*\n.*\n\s+\[list (.*)\] \\',
            plan.files["top.tcl"])
        self.assertEqual(len(matches), 1)
        return re.findall(r'"([^"]+)"', matches[0])

    def test_key_src_attrs(self):
        blocks = [("top.outer", {}), ("handmade", {"files": ["handmade.v"]})]
        def plan_with(handmade):
            platform = self.platform(blocks=blocks)
            platform.extra_files["handmade.v"] = handmade
            return self.prepare(platform)
        generated = (
            '(* src = "{path}:{line}" *)\n'
            'module handmade(input clk, input [7:0] a, output reg [7:0] y);\n'
            '  (* src = "{path}:{line}" *)\n'
            '  always @(posedge clk) y <= (* src = "{path}:{line}" *) a ^ 8\'h5a;\n'
            '  /* src = "{path}:{line}" */\n'
            'endmodule\n')
        reference = plan_with(generated.format(path="a/gen.py", line=10))
        # Generated files that differ in their `src` attributes only.
        moved = plan_with(generated.format(path="b/gen.py", line=12))
        self.assertEqual(self.key(moved, "handmade"), self.key(reference, "handmade"))
        self.assertEqual(self.key(moved, "top.outer"), self.key(reference, "top.outer"))
        # Other attributes count.
        keep = plan_with(generated.format(path="a/gen.py", line=10)
                         .replace("(* src", "(* keep = 1 *) (* src", 1))
        self.assertNotEqual(self.key(keep, "handmade"), self.key(reference, "handmade"))

    def test_key_source_location(self):
        # The same design, elaborated from Python source at different line numbers.
        def plan_with(padding):
            scope = {}
            exec(compile("\n" * padding + "class Moved(Top): pass\n", "moved.py", "exec"),
                 globals(), scope)
            return self.prepare(elaboratable=scope["Moved"]())
        self.assertEqual(self.key(plan_with(1), "top.outer"),
                         self.key(plan_with(100), "top.outer"))

    def test_shared_files(self):
        platform = self.platform(blocks=[("top.outer", {}), ("top.other", {})])
        platform.extra_files["handmade.v"] = HANDMADE_V.replace(
            "always @(posedge clk) y <= a ^ 8'h5a;",
            "`include \"handmade.vh\"\n    helper u_helper(.clk(clk), .a(a), .y(y));")
        platform.add_file("handmade.vh", "// header\n")
        platform.add_file("helper.v", "module helper(input clk, input [7:0] a, output [7:0] y);"
                                      " assign y = a; endmodule")
        platform.add_file("unrelated.v", "module unrelated(); endmodule")
        platform.add_file("defines.v", "`define WIDTH 8")
        plan = self.prepare(platform)
        tcl = plan.files["top.tcl"]
        # The top-level design reads every file.
        for filename in ["handmade.v", "helper.v", "unrelated.v", "defines.v"]:
            self.assertIn(f'add_files "{filename}"\n', tcl)
        # A block reads the files that define what it instantiates, transitively, and the files
        # that define nothing that can be found.
        self.assertEqual(self.sources(plan, "top.outer"),
                         ["handmade.v", "helper.v", "defines.v", "top_ooc_outer.v"])
        self.assertEqual(self.sources(plan, "top.other"),
                         ["defines.v", "top_ooc_other.v"])

        def key_after(filename, text):
            changed = self.platform(blocks=[("top.outer", {}), ("top.other", {})])
            for name, contents in platform.extra_files.items():
                changed.extra_files[name] = contents
            changed.extra_files[filename] = text
            return self.prepare(changed)
        reference = {module: self.key(plan, module) for module in ["top.outer", "top.other"]}
        for filename, outer_changes, other_changes in [
                    ("helper.v",    True,  False),
                    ("handmade.vh", True,  False),
                    ("unrelated.v", False, False),
                    ("defines.v",   True,  True),
                ]:
            changed = key_after(filename, platform.extra_files[filename] + "// changed\n")
            self.assertEqual(self.key(changed, "top.outer") != reference["top.outer"],
                             outer_changes, filename)
            self.assertEqual(self.key(changed, "top.other") != reference["top.other"],
                             other_changes, filename)

    def test_shared_files_vhdl(self):
        platform = self.platform()
        platform.extra_files["handmade.v"] = HANDMADE_V.replace(
            "always @(posedge clk) y <= a ^ 8'h5a;", "Vcore u_vcore(.clk(clk), .a(a), .y(y));")
        platform.add_file("vcore.vhd",
            "-- entity Unrelated is\n"
            "entity VCORE is port (clk : in bit); end entity;\n")
        platform.add_file("other.vhd", "entity other is end entity;\n")
        plan = self.prepare(platform)
        self.assertEqual(self.sources(plan, "top.outer"),
                         ["handmade.v", "vcore.vhd", "top_ooc_outer.v"])

    def test_key_nested(self):
        blocks = [("top.outer", {}), ("top.outer.inner", {})]
        reference = self.prepare(self.platform(blocks=blocks))
        changed = self.prepare(self.platform(blocks=blocks), elaboratable=Top(inner_step=2))
        self.assertNotEqual(self.key(changed, "top.outer.inner"),
                            self.key(reference, "top.outer.inner"))
        # The outer block is synthesized against the stub of the inner block, which has not
        # changed.
        self.assertEqual(self.key(changed, "top.outer"), self.key(reference, "top.outer"))
        self.assertEqual(changed.files["top_ooc_outer.v"], reference.files["top_ooc_outer.v"])
        # A change in the ports of the inner block changes its stub.
        widened = self.prepare(self.platform(blocks=blocks), elaboratable=Top(inner_width=9))
        self.assertNotEqual(widened.files["top_ooc_outer_2e_inner_stub.v"],
                            reference.files["top_ooc_outer_2e_inner_stub.v"])
        self.assertNotEqual(self.key(widened, "top.outer"), self.key(reference, "top.outer"))

    def test_key_owned_file(self):
        blocks = [("top.outer", {}), ("handmade", {"files": ["handmade.v"]})]
        reference = self.prepare(self.platform(blocks=blocks))
        platform = self.platform(blocks=blocks)
        platform.extra_files["handmade.v"] += "// changed\n"
        changed = self.prepare(platform)
        self.assertNotEqual(self.key(changed, "handmade"), self.key(reference, "handmade"))
        # The owner of the file is a child of `top.outer`, which reads its stub.
        self.assertEqual(self.key(changed, "top.outer"), self.key(reference, "top.outer"))

    def test_wrong_toolchain(self):
        with self.assertRaisesRegex(NotImplementedError,
                r"^Out-of-context synthesis is not supported by the ISE toolchain$"):
            self.platform(toolchain="ISE")

    def test_wrong_module(self):
        platform = MockXilinxPlatform()
        with self.assertRaisesRegex(TypeError,
                r"^Module name must be a non-empty string, not 1$"):
            platform.add_ooc_block(1)
        with self.assertRaisesRegex(TypeError,
                r"^Module name must be a non-empty string, not ''$"):
            platform.add_ooc_block("")
        with self.assertRaisesRegex(ValueError,
                r"^Module name 'a b' must not contain whitespace$"):
            platform.add_ooc_block("a b")

    def test_wrong_duplicate(self):
        platform = MockXilinxPlatform()
        platform.add_ooc_block("top.outer")
        with self.assertRaisesRegex(ValueError,
                r"^Module 'top.outer' is already an out-of-context block$"):
            platform.add_ooc_block("top.outer")

    def test_wrong_files(self):
        platform = MockXilinxPlatform()
        with self.assertRaisesRegex(TypeError,
                r"^Files must be an iterable of strings, not 'a.v'$"):
            platform.add_ooc_block("top.outer", files="a.v")
        with self.assertRaisesRegex(TypeError,
                r"^File name must be a string, not 1$"):
            platform.add_ooc_block("top.outer", files=[1])

    def test_wrong_constraints(self):
        platform = MockXilinxPlatform()
        with self.assertRaisesRegex(TypeError,
                r"^Constraints must be a string or None, not 1$"):
            platform.add_ooc_block("top.outer", constraints=1)

    def test_wrong_top(self):
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'top' is the top-level module of the design$"):
            self.prepare(self.platform(blocks=[("top", {})]))

    def test_wrong_undefined(self):
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'handmade' is not defined by the design, and no files "
                r"defining it were given$"):
            self.prepare(self.platform(blocks=[("handmade", {})]))

    def test_wrong_not_instantiated(self):
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'nowhere' is not instantiated in the design$"):
            self.prepare(self.platform(blocks=[("nowhere", {"files": ["handmade.v"]})]))
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'top.missing' is not defined by the design$"):
            self.prepare(self.platform(blocks=[("top.missing", {})]))

    def test_wrong_file_not_added(self):
        with self.assertRaisesRegex(ValueError,
                r"^File 'nope.v' of out-of-context block 'top.outer' has not been added to "
                r"the platform$"):
            self.prepare(self.platform(blocks=[("top.outer", {"files": ["nope.v"]})]))

    def test_wrong_file_shared(self):
        with self.assertRaisesRegex(ValueError,
                r"^File 'handmade.v' is used by out-of-context blocks 'top.outer' and "
                r"'handmade'$"):
            self.prepare(self.platform(blocks=[
                ("top.outer", {"files": ["handmade.v"]}),
                ("handmade", {"files": ["handmade.v"]}),
            ]))

    def test_wrong_rename(self):
        platform = self.platform(blocks=[("top.outer", {})])
        platform.add_file("collide.v", "module top_ooc_outer(); endmodule")
        class Collide(Top):
            def elaborate(self, platform):
                m = super().elaborate(platform)
                m.submodules.collide = Instance("top_ooc_outer")
                return m
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'top.outer' cannot be renamed to 'top_ooc_outer', since a "
                r"module with that name exists$"):
            self.prepare(platform, elaboratable=Collide())

    def test_wrong_stem(self):
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context blocks 'top.handmade' and 'handmade' would both use the file "
                r"name prefix top_ooc_handmade$"):
            self.prepare(self.platform(blocks=[
                ("top.handmade", {}),
                ("handmade", {"files": ["handmade.v"]}),
            ]))

    def test_wrong_undefined_in_design(self):
        with self.assertRaisesRegex(ValueError,
                r"^Out-of-context block 'top.missing' is not defined by the design$"):
            self.prepare(self.platform(blocks=[("top.missing", {"files": ["handmade.v"]})]))


class XilinxVivadoScriptTestCase(FHDLTestCase):
    def prepare(self, **kwargs):
        return MockXilinxPlatform().prepare(Top(), **kwargs).files["top.tcl"]

    def test_script_after_opt(self):
        self.assertNotIn("script_after_opt", self.prepare())
        tcl = self.prepare(script_after_opt="power_opt_design")
        self.assertIn("opt_design\npower_opt_design\nplace_design\n", tcl)

    def test_post_route_phys_opt(self):
        self.assertIn("\nphys_opt_design\n", self.prepare())
        self.assertIn("\nphys_opt_design\n", self.prepare(post_route_phys_opt=True))
        self.assertNotIn("phys_opt_design", self.prepare(post_route_phys_opt=False))
