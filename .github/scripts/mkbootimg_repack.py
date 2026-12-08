#!/usr/bin/env python3
"""Build a flashable boot.img from an original boot header + ramdisk and a new kernel.

Layout (Android boot.img, MT6580):
  [page 0]      header (magic/cmdline/addresses)  -- kept byte-for-byte
  [page 1..]    kernel, zero-padded to the original kernel slot
  [next page]   ramdisk.gz
  ...           zero padding to image end

The header's kernel_size is intentionally left at the ORIGINAL value so the
bootloader computes the same ramdisk offset as the stock ROM. The new kernel
is written at the start of the kernel slot and the remainder is zeroed.
"""
import struct, sys

def align(x, page):
    return (x + page - 1) // page * page

def build(header_path, ramdisk_path, kernel_path, out_path, image_size=None):
    header = open(header_path, 'rb').read()
    ramdisk = open(ramdisk_path, 'rb').read()
    kernel = open(kernel_path, 'rb').read()

    assert header[:8] == b'ANDROID!', 'bad boot header'
    kern_sz, kern_addr, rd_sz, rd_addr, sec_sz, sec_addr, tags_addr, page = \
        struct.unpack_from('<8I', header, 8)
    assert page in (2048, 4096), f'unexpected page size {page}'

    kernel_slot = align(kern_sz, page)          # original kernel slot incl. padding
    ko = page                                    # kernel starts at page 1
    ro = ko + kernel_slot                        # ramdisk offset (matches stock)
    total = image_size or align(ro + len(ramdisk), page)

    print(f'page={page} kernel_size(hdr)={kern_sz} slot={kernel_slot}')
    print(f'new kernel={len(kernel)} ramdisk={len(ramdisk)} total={total}')
    assert len(kernel) <= kernel_slot, \
        f'kernel too large: {len(kernel)} > {kernel_slot}'

    out = bytearray(total)
    out[:len(header)] = header[:len(header)]    # header page (kept verbatim)
    out[ko:ko+len(kernel)] = kernel             # new kernel + implicit zero pad
    out[ro:ro+len(ramdisk)] = ramdisk           # stock ramdisk
    open(out_path, 'wb').write(out)
    print(f'wrote {out_path} ({len(out)} bytes)')

if __name__ == '__main__':
    build(sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4],
          int(sys.argv[5]) if len(sys.argv) > 5 else None)
