Xilinx
######

.. currentmodule:: amaranth.vendor

The :class:`XilinxPlatform` class provides a base platform to support Xilinx toolchains.

The ISE, Vivado, and Symbiflow toolchains are supported.

.. autoclass:: XilinxPlatform


Out-of-context synthesis
========================

With the Vivado toolchain, parts of a large design can be synthesized out of context: each part is synthesized on its own into a design checkpoint, and the rest of the design is synthesized against the checkpoints. Independent parts are synthesized in parallel, and an unchanged part can be taken from a cache instead of being synthesized again.

A part is named with :meth:`XilinxPlatform.add_ooc_block`, by the name its module has in the Verilog that Amaranth emits; for example, ``"top.cpu"`` is the submodule ``cpu`` of the design ``top``. A module defined by Verilog or VHDL files added with :meth:`~amaranth.build.plat.Platform.add_file` may be named too, together with those files. Parts may be nested: a part defined by the design contains the parts it instantiates, and a part defined by files contains the parts defined by files whose module names its own files mention outside of comments.

.. code::

    platform.add_ooc_block("top.cpu")
    platform.add_ooc_block("top.cpu.fpu", constraints="create_clock -period 10 [get_ports clk]")
    platform.add_ooc_block("vendor_core", files=["vendor_core.v"])
    platform.add_ooc_block("vendor_core_fifo", files=["vendor_core_fifo.v"])
    platform.build(Top(), ooc_cache_dir="/var/cache/amaranth-ooc", ooc_jobs=2)

The following overrides apply:

* ``ooc_cache_dir`` names a directory in which checkpoints are cached. Each checkpoint is stored under a key covering every input of its synthesis and nothing else: a change to a file that a part does not read, or to the ``src`` attributes of a Verilog file, leaves its key unchanged, and the Vivado log has a line for each part saying whether its checkpoint was found. Without this override, every part is synthesized on every build.
* ``ooc_jobs`` limits the number of synthesis runs that execute at once. By default, all runs that can execute at once do.

Vivado cannot synthesize a module with an escaped name such as ``\top.cpu`` on its own, so a part defined by the design is renamed to ``{{name}}_ooc_{{part}}`` in the generated Verilog, for example ``top_ooc_cpu`` or ``top_ooc_cpu_2e_fpu``. The names of its instances do not change, so hierarchical paths in constraints stay valid. A part defined by files keeps its name.
