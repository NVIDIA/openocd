# ARM GDB Register Cache Tests

These native tests use a memory-only ARM backend. They compile the actual
ARM register-cache and GDB packet paths and link the configured OpenOCD
library for other helpers. No adapter, probe or physical target is initialized.

Build OpenOCD first, then run from the source root with the matching libusb
flags. For a system libusb installation, for example:

```bash
src/target/tests/run_arm_gdb_tests.sh /path/to/openocd/build --libusb \
  -I/usr/include/libusb-1.0 -lusb-1.0
SANITIZERS=1 src/target/tests/run_arm_gdb_tests.sh /path/to/openocd/build --libusb \
  -I/usr/include/libusb-1.0 -lusb-1.0
```

The build directory defaults to `build` under the source root. A
cross-compiled archive cannot be linked into the native test executable.
Temporary test artifacts are removed on exit.

Supply the include paths, library paths and libraries selected by your
OpenOCD build after `--libusb`. Alternatively, put one argument per line in
`arm-gdb-libusb-flags.txt` in the build directory. The runner does not evaluate
that file as shell code or select a different libusb installation. Custom
shared-library locations must also be available to the runtime loader.

Coverage includes ARM register numbering and mode-specific storage,
single-register and bulk GDB packets, banked SP/LR and FIQ registers,
floating-point registers, malformed packets, register cache misses and
preservation of dirty register values. Packet replies use a local socket pair.
A successful run asserts that no hardware register writes occurred.
Physical context flush/resume behavior requires live-target validation.
