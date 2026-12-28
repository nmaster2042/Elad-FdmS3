#!/usr/bin/env python3
"""
Standalone firmware extractor for the ELAD FDM-S3 SDR receiver.
Extracts the Cypress FX3 USB 3.0 firmware (from ELAD_basic_USB_FX3.dll) and the
5 Xilinx FPGA bitstreams (from ExtIOmc_ELAD_FDMS3*.dll) from an official
ELAD FDM-SW2 installation directory.

Usage:
    python3 extract_elads3_firmware.py /path/to/ELAD_FDM-SW2 -o /usr/local/share/elads3/firmware
"""

import argparse
import hashlib
import struct
import sys
from pathlib import Path
from typing import List, Optional, Tuple

# Cypress FX3 binary magic signature
FX3_MAGIC = b"CY"

# Xilinx Slave Serial bit-reversed sync word (0xAA995566 bit-reversed per byte)
XILINX_BITREV_SYNC = b"\x55\x99\xaa\x66"

# Exact ELAD FDM-S3 FPGA bitstream length in bytes (0x256E64)
FDMS3_BITSTREAM_SIZE = 2453092

# Ordered sample-rate bitstreams embedded in ExtIOmc_ELAD_FDMS3.dll
RATE_TAGS = ("192k", "3072k", "6144k", "12288k", "24576k")


def parse_fx3_image(blob: bytes, start_offset: int) -> Optional[Tuple[List[Tuple[int, int, bytes]], int]]:
    """
    Parse a Cypress FX3 binary firmware image starting at `start_offset`.
    Returns (list of (wValue, wIndex, data) USB control segments, total_image_bytes)
    or None if the signature/checksum is invalid.
    """
    if start_offset + 4 > len(blob):
        return None
    if blob[start_offset:start_offset + 2] != FX3_MAGIC:
        return None

    img_type = blob[start_offset + 3]
    # Standard Cypress FX3 executable image type is 0xB0
    if img_type != 0xB0:
        return None

    pos = start_offset + 4
    segments: List[Tuple[int, int, bytes]] = []
    checksum = 0

    while pos + 8 <= len(blob):
        length_words, address = struct.unpack_from("<II", blob, pos)
        pos += 8

        if length_words == 0:
            # End of image: the next 4 bytes hold the 32-bit additive checksum
            if pos + 4 > len(blob):
                return None
            (expected_csum,) = struct.unpack_from("<I", blob, pos)
            pos += 4
            if (checksum & 0xFFFFFFFF) != expected_csum:
                return None
            if len(segments) < 2:
                return None
            return segments, (pos - start_offset)

        byte_len = length_words * 4
        # Sanity check against false-positive 'CY' matches
        if byte_len > 512 * 1024 or pos + byte_len > len(blob):
            return None

        sec_data = blob[pos:pos + byte_len]
        for (w,) in struct.iter_unpack("<I", sec_data):
            checksum = (checksum + w) & 0xFFFFFFFF
        pos += byte_len

        # Split section into USB Control Transfer chunks <= 4096 bytes (matching ELAD SW2)
        chunk_max = 4096
        for off in range(0, len(sec_data), chunk_max):
            chunk = sec_data[off:off + chunk_max]
            cur_addr = address + off
            w_value = cur_addr & 0xFFFF
            w_index = (cur_addr >> 16) & 0xFFFF
            segments.append((w_value, w_index, chunk))

    return None


def find_fx3_in_file(filepath: Path) -> Optional[List[Tuple[int, int, bytes]]]:
    """Scan a binary file for a valid embedded Cypress FX3 firmware image."""
    data = filepath.read_bytes()
    idx = 0
    while True:
        idx = data.find(FX3_MAGIC, idx)
        if idx == -1:
            return None
        parsed = parse_fx3_image(data, idx)
        if parsed is not None:
            segments, total_size = parsed
            if total_size > 16384:  # Real FX3 firmware images are > 50 KB
                return segments
        idx += 1


def extract_fdms3_bitstreams(filepath: Path) -> List[bytes]:
    """
    Extract the 5 Xilinx FPGA bitstreams (2,453,092 bytes each) embedded in
    ExtIOmc_ELAD_FDMS3*.dll using the bit-reversed Xilinx sync word (55 99 AA 66).
    """
    data = filepath.read_bytes()
    bitstreams: List[bytes] = []
    search_pos = 0

    while True:
        sync_pos = data.find(XILINX_BITREV_SYNC, search_pos)
        if sync_pos == -1:
            break

        # Walk backwards over the 0xFF dummy preamble preceding 55 99 AA 66
        start = sync_pos
        while start > 0 and data[start - 1] == 0xFF and (sync_pos - start) < 128:
            start -= 1

        end = start + FDMS3_BITSTREAM_SIZE
        if end > len(data):
            break

        chunk = data[start:end]
        # Verify the trailing Xilinx bit-reversed NOP words (04 00 04 00)
        if chunk[-8:] == b"\x04\x00\x04\x00\x04\x00\x04\x00":
            bitstreams.append(chunk)
            search_pos = end
        else:
            search_pos = sync_pos + 4

    return bitstreams


def write_fx3_segments_txt(segments: List[Tuple[int, int, bytes]], out_path: Path) -> None:
    """Write FX3 USB control transfer segments in the format expected by libelads3."""
    with out_path.open("w", encoding="utf-8") as f:
        for w_val, w_idx, chunk in segments:
            hex_str = chunk.hex()
            f.write(f"{w_val:04x} {w_idx} {hex_str}\n")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Extract ELAD FDM-S3 FX3 and FPGA firmwares from an ELAD FDM-SW2 installation."
    )
    parser.add_argument(
        "sw2_path",
        type=Path,
        help="Path to ELAD FDM-SW2 installation directory (or ExtIOmc_ELAD_FDMS3.dll)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        default=Path("./firmware"),
        help="Output directory for extracted firmware files (default: ./firmware)",
    )
    args = parser.parse_args()

    src: Path = args.sw2_path.expanduser().resolve()
    out_dir: Path = args.output.expanduser().resolve()

    if not src.exists():
        print(f"[ERROR] Path not found: {src}", file=sys.stderr)
        return 1

    files: List[Path] = []
    if src.is_file():
        files = [src]
    else:
        for ext in ("*.dll", "*.DLL", "*.exe", "*.EXE", "*.bin", "*.BIN", "*.img", "*.IMG"):
            files.extend(src.rglob(ext))

    if not files:
        print(f"[ERROR] No DLL/EXE/BIN files found in: {src}", file=sys.stderr)
        return 1

    # Deduplicate files with identical content (e.g. ExtIOmc_ELAD_FDMS3.dll and *_v1_12_0_0.dll)
    unique_files: List[Path] = []
    seen_hashes = set()
    for fp in sorted(set(files)):
        try:
            digest = hashlib.sha256(fp.read_bytes()).hexdigest()
        except OSError:
            continue
        if digest not in seen_hashes:
            seen_hashes.add(digest)
            unique_files.append(fp)

    # Prioritize ELAD-specific DLLs first for faster scanning
    unique_files.sort(key=lambda p: (0 if "elad" in p.name.lower() else 1, p.name.lower()))

    out_dir.mkdir(parents=True, exist_ok=True)

    fx3_found = False
    fpga_found = False

    print(f"[*] Scanning {len(unique_files)} unique binary file(s) in {src}...")

    for fp in unique_files:
        # 1. Search for Cypress FX3 firmware image (typically in ELAD_basic_USB_FX3.dll)
        if not fx3_found:
            segments = find_fx3_in_file(fp)
            if segments:
                fx3_out = out_dir / "fx3_segments.txt"
                write_fx3_segments_txt(segments, fx3_out)
                total_bytes = sum(len(s[2]) for s in segments)
                print(f"[OK] Extracted FX3 firmware from {fp.name} -> {fx3_out} ({len(segments)} segments, {total_bytes} bytes)")
                fx3_found = True

        # 2. Search for the 5 FDM-S3 FPGA bitstreams (in ExtIOmc_ELAD_FDMS3*.dll)
        if not fpga_found and "fdms3" in fp.name.lower():
            bitstreams = extract_fdms3_bitstreams(fp)
            if len(bitstreams) == len(RATE_TAGS):
                for tag, bs in zip(RATE_TAGS, bitstreams):
                    out_fpga = out_dir / f"fdms3_fpga_{tag}.bin"
                    out_fpga.write_bytes(bs)
                    sha = hashlib.sha256(bs).hexdigest()[:16]
                    print(f"[OK] Extracted FPGA {tag:<6} from {fp.name} -> {out_fpga} ({len(bs)} bytes, sha256={sha})")
                fpga_found = True

        if fx3_found and fpga_found:
            break

    print("\n--- Extraction Summary ---")
    print(f"FX3 Firmware   : {'OK (fx3_segments.txt)' if fx3_found else 'NOT FOUND'}")
    print(f"FPGA Bitstreams: {'5/5 OK' if fpga_found else 'NOT FOUND'}")

    if not fx3_found or not fpga_found:
        print(
            "\n[!] Missing firmware files. Please point to the complete ELAD FDM-SW2 "
            "directory containing ELAD_basic_USB_FX3.dll and ExtIOmc_ELAD_FDMS3.dll.",
            file=sys.stderr,
        )
        return 2

    print(f"\n[SUCCESS] All 6 firmware files are ready in: {out_dir}")
    print(f"To install system-wide: sudo mkdir -p /usr/local/share/elads3/firmware && sudo cp {out_dir}/* /usr/local/share/elads3/firmware/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
