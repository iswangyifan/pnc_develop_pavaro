# Third-Party Notices

This distribution bundles the following Linux shared libraries so the included
`ebag_reader` executable can run without separately installing its direct
non-glibc runtime dependencies:

- bzip2 (`libbz2.so.1.0`)
- Protocol Buffers (`libprotobuf.so.32`)
- LZ4 (`liblz4.so.1`)
- Zstandard (`libzstd.so.1`)
- GNU C++ runtime (`libstdc++.so.6` and `libgcc_s.so.1`)
- zlib (`libz.so.1`)

The copyright notices supplied by their Debian packages are included in
`assets/licenses/`. `assets/BUILD_INFO.txt` records the source revision and
the generated executable checksum.
