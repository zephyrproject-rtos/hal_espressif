# Copyright (c) 2025-2026 Espressif Systems (Shanghai) Co., Ltd.
# SPDX-License-Identifier: Apache-2.0

"""
Generate Zephyr flash partition tables (DTSI) for Espressif SoCs.

Usage:
  python3 esp_genpartition.py -s <scheme.yml> [-b <boot-offset>] [-c] [-v...] [<output-dir>]

  -s/--scheme       Partition scheme file (YAML), see schemes/*.yml.
  -b/--boot-offset  Flash offset of the first partition in bytes (default 0x0).
  -c/--check        Only verify the scheme; write nothing.
  -v/--verbose      Repeat for more output. By default a run prints one line,
                    followed by the errors and warnings. -v adds the status of
                    every flash size and the written files, -vv the full
                    layouts.
  <output-dir>      Where to write the files (default: current directory),
                    normally <zephyr>/dts/vendor/espressif/.

One run generates partitions_<offset>_<name>_<N>M.dtsi for every flash size of
the scheme and the partitions_<offset>_<name>.dtsi wrapper, which includes the
table for the scheme's default flash size. The scheme is always verified first;
nothing is written if it has errors.

Scheme file format (sizes in kB):

  name: default             # output file name stem (default: file name)

  flash_sizes_mb:           # optional, default 2, 4, 8, 16, 32, 64, 128
    - 2
    - 4

  default_flash_mb: 4       # optional, default 4; size used by the wrapper

  align: 4                  # optional, default 4; flash erase alignment of
                            # every partition start and size

  partitions:
    - name: boot            # fixed size partition
      label: mcuboot
      size: 64

    - name: slot0           # shares the remaining space by weight
      label: image-0
      weight: 1
      align: 64             # overrides the top-level "align" for this
                            # partition, e.g. cache-mapped images

  The first entry starts at the boot offset and its size is reduced by it.
  Every partition must start on its alignment: its own "align" if it has one,
  otherwise the top-level "align". Sizes must be multiples of the top-level
  "align". "weight" entries split the space left by the fixed entries in
  blocks of their alignment (the least common multiple if they differ).
  Space that cannot be shared by weight in whole blocks stays unallocated:
  right before the last partition if that one is fixed, so that it ends the
  flash, or at the end of the flash if the last partition is weighted.

  Getting the layout right is up to the scheme. Every run checks the result:
  misaligned and overlapping partitions, partitions left with no space, and
  slot0*/slot1* pairs of different sizes (MCUboot needs equal slots) are
  errors and nothing is written. Gaps (unallocated space at the start, between
  partitions or at the end of the flash) are warnings: they are reported, and
  the files are still written.

Regenerate everything (all schemes/*.yml at offsets 0x0, 0x1000 and 0x2000):

  ./esp_genpartition_all.sh [<zephyr>/dts/vendor/espressif]
"""

import argparse
import math
import os
import sys

import yaml

COPYRIGHT = "Copyright (c) Espressif Systems (Shanghai) Co., Ltd."
DEFAULT_FLASH_SIZES_MB = [2, 4, 8, 16, 32, 64, 128]
DEFAULT_FLASH_MB = 4
SECTOR_KB = 4
DEFAULT_ALIGN_KB = SECTOR_KB

SCHEME_KEYS = {"name", "flash_sizes_mb", "default_flash_mb", "align", "partitions"}
ENTRY_KEYS = {"name", "label", "size", "weight", "align"}


def is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def entry_ref(i, e):
    return f"partitions[{i}] ({e['name']})" if e.get("name") else f"partitions[{i}]"


def load_scheme(path):
    """
    Load a partition scheme file and check its structure.

    :return: (scheme, errors); scheme is None if it cannot be used at all.
    """

    errors = []
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError) as e:
        return None, [str(e)]

    if not isinstance(data, dict):
        return None, ["the file must contain a mapping"]

    for key in sorted(set(data) - SCHEME_KEYS):
        errors.append(f"unknown key '{key}'")

    scheme = {
        "file": os.path.basename(path),
        "name": data.get("name", os.path.splitext(os.path.basename(path))[0]),
        "flash_sizes_mb": data.get("flash_sizes_mb", DEFAULT_FLASH_SIZES_MB),
        "default_flash_mb": data.get("default_flash_mb", DEFAULT_FLASH_MB),
        "align": data.get("align", DEFAULT_ALIGN_KB),
        "partitions": [],
    }

    if not isinstance(scheme["name"], str) or not scheme["name"]:
        errors.append("'name' must be a non-empty string")

    sizes = scheme["flash_sizes_mb"]
    if not isinstance(sizes, list) or not sizes or not all(is_int(s) and s > 0 for s in sizes):
        errors.append("'flash_sizes_mb' must be a non-empty list of positive integers")
        scheme["flash_sizes_mb"] = []
    elif len(set(sizes)) != len(sizes):
        errors.append("'flash_sizes_mb' has duplicate values")

    if scheme["default_flash_mb"] not in scheme["flash_sizes_mb"]:
        errors.append(f"'default_flash_mb' ({scheme['default_flash_mb']}) is not in 'flash_sizes_mb'")

    align = scheme["align"]
    if not is_int(align) or align <= 0 or align % SECTOR_KB:
        errors.append(f"'align' must be a positive multiple of {SECTOR_KB} kB")
        align = scheme["align"] = SECTOR_KB

    entries = data.get("partitions")
    if not isinstance(entries, list) or not entries:
        errors.append("missing 'partitions' list")
        return None, errors

    names = set()
    for i, raw in enumerate(entries):
        if not isinstance(raw, dict):
            errors.append(f"partitions[{i}]: entry must be a mapping")
            continue

        ref = entry_ref(i, raw)
        e = {
            "name": raw.get("name"),
            "label": raw.get("label"),
            "size": raw.get("size"),
            "weight": raw.get("weight"),
            "align": raw.get("align", align),
        }

        for key in sorted(set(raw) - ENTRY_KEYS):
            errors.append(f"{ref}: unknown key '{key}'")

        if not isinstance(e["name"], str) or not e["name"]:
            errors.append(f"{ref}: 'name' is required")
        elif e["name"] in names:
            errors.append(f"{ref}: duplicate name")
        else:
            names.add(e["name"])

        if not isinstance(e["label"], str) or not e["label"]:
            errors.append(f"{ref}: 'label' is required")

        if (e["size"] is None) == (e["weight"] is None):
            errors.append(f"{ref}: set exactly one of 'size' or 'weight'")
        if e["size"] is not None and (not is_int(e["size"]) or e["size"] <= 0
                                      or e["size"] % align):
            errors.append(f"{ref}: 'size' must be a positive multiple of {align} kB")
        if e["weight"] is not None and (not is_int(e["weight"]) or e["weight"] <= 0):
            errors.append(f"{ref}: 'weight' must be a positive integer")
        if not is_int(e["align"]) or e["align"] <= 0 or e["align"] % align:
            errors.append(f"{ref}: 'align' must be a positive multiple of the top-level "
                          f"'align' ({align} kB)")
            e["align"] = align

        scheme["partitions"].append(e)

    return scheme, errors


def check_alignment(scheme, flash_offset_kb):
    """
    Find alignment problems the scheme imposes regardless of the flash size.

    The first entry ends at its nominal size and weighted sizes are whole
    blocks, so when the block is a multiple of an entry's alignment, the start
    of that entry modulo its alignment only depends on the fixed sizes before
    it. The last entry follows the unallocated space and is checked per layout.

    :return: (errors, names of entries reported)
    """

    errors = []
    reported = set()
    entries = scheme["partitions"]
    block = weight_block(scheme)

    if entries[0]["size"] is not None and flash_offset_kb >= entries[0]["size"]:
        errors.append(f"{entry_ref(0, entries[0])}: size {entries[0]['size']} kB is not larger "
                      f"than the boot offset 0x{flash_offset_kb * 1024:x}")

    if flash_offset_kb % entries[0]["align"]:
        errors.append(f"{entry_ref(0, entries[0])}: starts at the boot offset "
                      f"0x{flash_offset_kb * 1024:x}, not aligned to {entries[0]['align']} kB")
        reported.add(entries[0]["name"])

    before_kb = 0
    weighted_before = False
    for i, e in enumerate(entries):
        predictable = not weighted_before or block % e["align"] == 0
        if 0 < i < len(entries) - 1 and predictable and before_kb % e["align"]:
            errors.append(f"{entry_ref(i, e)}: fixed sizes before it sum to {before_kb} kB, "
                          f"not a multiple of its {e['align']} kB alignment")
            reported.add(e["name"])
        if e["weight"] is not None:
            weighted_before = True
        else:
            before_kb += e["size"]

    return errors, reported


def weight_block(scheme):
    """Allocation block of the weighted entries: the LCM of their alignments."""

    aligns = [e["align"] for e in scheme["partitions"] if e["weight"] is not None]
    return math.lcm(*aligns) if aligns else scheme["align"]


def make_layout(scheme, flash_size_mb, flash_offset_kb, skip_align=()):
    """
    Create a partition layout for the given scheme, flash size and boot offset.

    The layout holds the scheme's entries only. Space that is not given to any
    entry is left out of it and reported by find_gaps().

    :return: (layout, errors, warnings); layout is a list of
             (name, label, offset_kb, size_kb) or None on errors.
    """

    errors = []
    block = weight_block(scheme)
    entries = scheme["partitions"]
    flash_kb = flash_size_mb * 1024

    fixed_kb = sum(e["size"] for e in entries if e["size"] is not None)
    sum_weights = sum(e["weight"] for e in entries if e["weight"] is not None)

    variable_kb = flash_kb - fixed_kb
    if variable_kb < 0:
        return None, [f"fixed partitions ({fixed_kb} kB) exceed the flash size"], []

    # Each weighted entry gets its share of the variable area, rounded down to
    # whole blocks, so entries of equal weight get equal sizes. Space that
    # cannot be shared by weight in whole blocks stays unallocated, before the
    # last partition if that one is fixed, so that it stays at the end of the
    # flash.
    variable_blocks = variable_kb // block
    sizes = {i: e["weight"] * variable_blocks // sum_weights * block
             for i, e in enumerate(entries) if e["weight"] is not None}
    unallocated_kb = variable_kb - sum(sizes.values())
    gap_index = len(entries) - 1 if entries[-1]["weight"] is None else len(entries)

    layout = []
    offset_kb = flash_offset_kb
    for i, e in enumerate(entries):
        if i == gap_index:
            offset_kb += unallocated_kb
        size_kb = e["size"] if e["size"] is not None else sizes[i]
        if i == 0:
            size_kb -= flash_offset_kb
            if size_kb <= 0:
                # A fixed first entry is already reported by check_alignment().
                if e["weight"] is not None:
                    errors.append(f"{entry_ref(i, e)}: no space left after the boot offset")
                return None, errors, []
        elif size_kb == 0:
            errors.append(f"{entry_ref(i, e)}: no space left for its weight")
        if offset_kb % e["align"] and e["name"] not in skip_align:
            errors.append(f"{entry_ref(i, e)}: 0x{offset_kb * 1024:x} is not aligned "
                          f"to {e['align']} kB")
        layout.append((e["name"], e["label"], offset_kb, size_kb))
        offset_kb += size_kb

    errors += check_slot_pairs(layout)
    warnings, overlaps = find_gaps(layout, flash_offset_kb, flash_kb)
    errors += overlaps

    return (None if errors else layout), errors, warnings


def check_slot_pairs(layout):
    """
    Check that every slot0<suffix> partition has the size of its slot1<suffix>
    partner, as MCUboot needs for swapping the images. A slot0 partition with
    no partner (a single slot scheme) is not checked.

    :return: errors
    """

    sizes = {name: size_kb for name, _, _, size_kb in layout}
    errors = []
    for name, size_kb in sizes.items():
        if not name.startswith("slot0"):
            continue
        partner = "slot1" + name[len("slot0"):]
        if partner in sizes and sizes[partner] != size_kb:
            errors.append(f"{name} ({size_kb} kB) and {partner} ({sizes[partner]} kB) differ "
                          "in size, MCUboot needs equal slot pairs")
    return errors


def find_gaps(layout, flash_offset_kb, flash_kb):
    """
    Check that the entries of a layout cover the flash from the boot offset to
    its end, one after the other.

    Overlaps are errors: an entry that starts before the previous one ends,
    before the boot offset, or ends past the end of the flash. Gaps are
    warnings: unallocated space before the first entry, between two entries
    or after the last one.

    :return: (warnings, errors)
    """

    warnings = []
    errors = []
    end_kb = flash_offset_kb
    end_name = None
    for name, _, offset_kb, size_kb in layout:
        if offset_kb > end_kb:
            where = (f"between {end_name} and {name}" if end_name
                     else f"between the boot offset and {name}")
            warnings.append(f"unallocated space {where}: {fmt_range(end_kb, offset_kb - end_kb)}")
        elif offset_kb < end_kb:
            what = (f"overlaps {end_name}, which ends at 0x{end_kb * 1024:x}" if end_name
                    else f"starts before the boot offset 0x{end_kb * 1024:x}")
            errors.append(f"{name}: {fmt_range(offset_kb, size_kb)} {what}")
        if offset_kb + size_kb >= end_kb:
            end_kb = offset_kb + size_kb
            end_name = name

    if end_kb < flash_kb:
        warnings.append(f"unallocated space at the end of the flash, after {end_name}: "
                        f"{fmt_range(end_kb, flash_kb - end_kb)}")
    elif end_kb > flash_kb:
        errors.append(f"{end_name}: ends at 0x{end_kb * 1024:x}, past the end of the flash "
                      f"at 0x{flash_kb * 1024:x}")

    return warnings, errors


def verify(scheme, flash_offset_kb):
    """
    Verify the scheme at the given boot offset for all of its flash sizes.

    :return: (scheme_errors, {flash_mb: (layout, errors, warnings)})
    """

    errors, reported = check_alignment(scheme, flash_offset_kb)
    results = {}
    for flash_mb in scheme["flash_sizes_mb"]:
        results[flash_mb] = make_layout(scheme, flash_mb, flash_offset_kb, reported)
    return errors, results


def fmt_range(offset_kb, size_kb):
    return f"0x{offset_kb * 1024:x}-0x{(offset_kb + size_kb) * 1024 - 1:x} ({size_kb} kB)"


def print_report(path, scheme, flash_offset_kb, scheme_errors, results, verbose,
                 written=(), out_dir=None):
    """
    Print the result of one run.

    A one-line summary is always printed, followed by every error and
    warning. Output goes to stderr if there are any, otherwise to stdout.
    verbose asks for more:
      1  status of every flash size and the written files
      2  plus the full layout of every flash size, gaps included
    """

    failed = bool(scheme_errors) or any(errors for _, errors, _ in results.values())
    num_warnings = sum(len(warnings) for _, _, warnings in results.values())
    title = f"{os.path.basename(path)} @ 0x{flash_offset_kb * 1024:x}"
    out = sys.stderr if failed or num_warnings else sys.stdout
    note = f", {num_warnings} warnings" if num_warnings else ""

    if failed:
        print(f"{title}: FAILED{note}", file=out)
    elif written:
        print(f"{title}: ok, {len(written)} files written to {out_dir}{note}", file=out)
    else:
        print(f"{title}: ok, {len(results)} flash sizes checked{note}", file=out)

    if verbose:
        print(f"  scheme '{scheme['name']}' ({path}), align {scheme['align']} kB, "
              f"weighted blocks {weight_block(scheme)} kB", file=out)

    for msg in scheme_errors:
        print(f"  error: {msg}", file=out)

    for flash_mb, (layout, errors, warnings) in results.items():
        if verbose:
            status = "FAIL" if errors else "warning" if warnings else "ok"
            print(f"  {flash_mb}M: {status}", file=out)
        for kind, msgs in (("error", errors), ("warning", warnings)):
            for msg in msgs:
                print(f"    {kind}: {msg}" if verbose else f"  {flash_mb}M: {kind}: {msg}",
                      file=out)
        if not layout or verbose < 2:
            continue
        end_kb = flash_offset_kb
        for name, label, offset_kb, size_kb in layout:
            if offset_kb > end_kb:
                print(f"    {'(unallocated)':<24} {fmt_range(end_kb, offset_kb - end_kb)}",
                      file=out)
            print(f"    {name:<24} {fmt_range(offset_kb, size_kb)} \"{label}\"", file=out)
            end_kb = max(end_kb, offset_kb + size_kb)
        if end_kb < flash_mb * 1024:
            print(f"    {'(unallocated)':<24} {fmt_range(end_kb, flash_mb * 1024 - end_kb)}",
                  file=out)

    if verbose:
        for path_out in written:
            print(f"  written: {path_out}", file=out)


def header(scheme, flash_offset_kb):
    note = [
        " *",
        f" * The ROM loads the bootloader from 0x{flash_offset_kb * 1024:x}; flash below it "
        "is not part of these partitions.",
    ] if flash_offset_kb else []
    return [
        "/*",
        f" * {COPYRIGHT}",
        " *",
        " * SPDX-License-Identifier: Apache-2.0",
        " *",
        " * Generated file, do not edit. Change the scheme in hal_espressif and regenerate:",
        " *   python3 zephyr/scripts/partitions/esp_genpartition.py",
        f" *     -s zephyr/scripts/partitions/schemes/{scheme['file']} "
        f"-b 0x{flash_offset_kb * 1024:x} $ZEPHYR_BASE/dts/vendor/espressif",
        *note,
        " */",
        "",
    ]


def write_file(output_path, file_name, lines):
    output_file = os.path.join(output_path, file_name)
    with open(output_file, "w") as f:
        f.write("\n".join(lines))
    return output_file


def table_file_name(scheme, flash_size_mb, flash_offset_kb):
    return f"partitions_0x{flash_offset_kb * 1024:x}_{scheme['name']}_{flash_size_mb}M.dtsi"


def generate_partition_table_dtsi(output_path, scheme, flash_size_mb, flash_offset_kb, layout):
    """Generate a DTSI file with a static flash partition layout."""

    output = header(scheme, flash_offset_kb)
    output.append("&flash0 {")
    output.append("\tpartitions {")
    output.append("\t\tranges;")
    output.append("\t\t#address-cells = <1>;")
    output.append("\t\t#size-cells = <1>;")

    for name, label, offset_kb, size_kb in layout:
        offset = offset_kb * 1024
        output.append("")
        output.append(f"\t\t{name.replace('-', '_')}_partition: partition@{offset:x} {{")
        output.append("\t\t\tcompatible = \"zephyr,mapped-partition\";")
        output.append(f"\t\t\treg = <0x{offset:x} DT_SIZE_K({size_kb})>;")
        output.append(f"\t\t\tlabel = \"{label}\";")
        output.append("\t\t};")

    output.append("\t};")
    output.append("};")
    output.append("")

    return write_file(output_path, table_file_name(scheme, flash_size_mb, flash_offset_kb), output)


def generate_default_partition_table_dtsi(output_path, scheme, flash_offset_kb):
    """Generate the wrapper DTSI that selects the scheme's default flash size."""

    output = header(scheme, flash_offset_kb)
    output.append("#include <espressif/"
                  f"{table_file_name(scheme, scheme['default_flash_mb'], flash_offset_kb)}>")
    output.append("")

    return write_file(output_path,
                      f"partitions_0x{flash_offset_kb * 1024:x}_{scheme['name']}.dtsi", output)


def main():
    parser = argparse.ArgumentParser(
        description="Generate Espressif flash partition tables (DTSI).")
    parser.add_argument("-s", "--scheme", required=True,
                        help="partition scheme file (YAML)")
    parser.add_argument("-b", "--boot-offset", default="0x0", type=lambda v: int(v, 0),
                        help="flash offset of the first partition in bytes (default: 0x0)")
    parser.add_argument("-c", "--check", action="store_true",
                        help="only verify the scheme, write nothing")
    parser.add_argument("-v", "--verbose", action="count", default=0,
                        help="-v: per flash size status and written files, -vv: plus full layouts")
    parser.add_argument("output_dir", nargs="?", default=os.getcwd(),
                        help="output directory (default: current directory)")
    args = parser.parse_args()

    if args.boot_offset < 0 or args.boot_offset % (SECTOR_KB * 1024):
        parser.error(f"boot offset must be a multiple of {SECTOR_KB} kB")

    output_path = os.path.realpath(args.output_dir)
    flash_offset_kb = args.boot_offset // 1024

    scheme, errors = load_scheme(args.scheme)
    if errors:
        print(f"{os.path.basename(args.scheme)}: FAILED", file=sys.stderr)
        for msg in errors:
            print(f"  error: {msg}", file=sys.stderr)
        sys.exit(1)

    scheme_errors, results = verify(scheme, flash_offset_kb)
    failed = bool(scheme_errors) or any(errors for _, errors, _ in results.values())

    written = []
    if not args.check and not failed:
        for flash_mb, (layout, _, _) in results.items():
            written.append(generate_partition_table_dtsi(output_path, scheme, flash_mb,
                                                         flash_offset_kb, layout))
        written.append(generate_default_partition_table_dtsi(output_path, scheme,
                                                             flash_offset_kb))

    print_report(args.scheme, scheme, flash_offset_kb, scheme_errors, results,
                 args.verbose, written, args.output_dir)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
