Xilinx
######

.. currentmodule:: amaranth.vendor

The :class:`XilinxPlatform` class provides a base platform to support Xilinx toolchains.

The ISE, Vivado, and Symbiflow toolchains are supported.

.. autoclass:: XilinxPlatform


Out-of-context synthesis
========================

With the Vivado toolchain, parts of a large design can be synthesized out of context: each part is synthesized on its own into a design checkpoint, while the rest of the design is synthesized against black box stubs of the parts. The parts and the rest of the design are synthesized in parallel, the checkpoints are then placed into their cells, and an unchanged part can be taken from a cache instead of being synthesized again.

A part is named with :meth:`XilinxPlatform.add_ooc_block`, by the name its module has in the Verilog that Amaranth emits; for example, ``"top.cpu"`` is the submodule ``cpu`` of the design ``top``. A module defined by Verilog or VHDL files added with :meth:`~amaranth.build.plat.Platform.add_file` may be named too, together with those files. Parts may be nested: a part defined by the design contains the parts it instantiates, and a part defined by files contains the parts defined by files whose module names its own files mention outside of comments.

.. code::

    platform.add_ooc_block("top.cpu")
    platform.add_ooc_block("top.cpu.fpu", constraints="create_clock -period 10 [get_ports clk]")
    platform.add_ooc_block("vendor_core", files=["vendor_core.v"])
    platform.add_ooc_block("vendor_core_fifo", files=["vendor_core_fifo.v"])
    platform.build(Top(), ooc_cache_dir="/var/cache/amaranth-ooc", ooc_jobs=2)

The following overrides apply:

* ``ooc_cache_dir`` names a directory in which checkpoints are cached. Each checkpoint is stored under a key covering every input of its synthesis and nothing else: a change to a file that a part does not read, or to the ``src`` attributes of a Verilog file, leaves its key unchanged, and the Vivado log has a line for each part saying whether its checkpoint was found, and how long the synthesis of a part that was not found took. Without this override, every part is synthesized on every build.
* ``ooc_jobs`` limits the number of synthesis runs that execute at once. By default, it is the number of processors of the machine running Vivado. Each run is a separate Vivado process, which may need several gigabytes of memory for a large part; on a machine with many processors and little memory, set it lower.

The rest of the design is synthesized while the parts are, against black box stubs that declare the ports the design connects. A part defined by files that the design instantiates must therefore be instantiated without parameters, with the same direction and width of each port in every instance. Once synthesis has finished, the rest of the design and the checkpoints of all parts are linked into one design in a single ``link_design`` step, and the constraint files are applied to the linked design. A constraint that names cells inside of a part has no objects to apply to while the rest of the design is synthesized; the message Vivado emits for it at that point (``Vivado 12-4739``) is lowered to a warning, and the constraint applies once the design is linked. A constraint that still names no objects in the linked design causes a critical warning as usual.

A part defined by Verilog files that only another part defined by files instantiates has a stub too, declaring the ports its files declare with the default values of its parameters, as read by Yosys. The part instantiating it is synthesized against that stub, so a change inside of the inner part that keeps its ports leaves the outer part in the cache. If the ports cannot be determined, for example because a file is a VHDL file or includes another file, a warning is emitted and the inner part is synthesized first; the outer part is then synthesized against its checkpoint, and is synthesized again whenever the inner part changes.

Vivado cannot synthesize a module with an escaped name such as ``\top.cpu`` on its own, so a part defined by the design is renamed to ``{{name}}_ooc_{{part}}`` in the generated Verilog, for example ``top_ooc_cpu`` or ``top_ooc_cpu_2e_fpu``. The names of its instances do not change, so hierarchical paths in constraints stay valid. A part defined by files keeps its name.

Synthesis does not optimize across the boundary of a part: logic that would be shared, propagated as a constant, or removed across the boundary is kept on both sides, so each part costs some resources compared to synthesizing the design as a whole. Parts are best drawn at interfaces that are registered and fully used on both sides.
