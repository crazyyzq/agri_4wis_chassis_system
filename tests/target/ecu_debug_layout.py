"""Locate firmware state from the supplied ELF; never use hard-coded offsets."""

import struct


def _name(die):
    return (
        die.attributes["DW_AT_name"].value.decode()
        if "DW_AT_name" in die.attributes
        else ""
    )


class DwarfLayout:
    def __init__(self, elf, cpu):
        self.cpu = cpu
        self.types = {}
        self.enum = {}
        for cu in elf.get_dwarf_info().iter_CUs():
            for die in cu.iter_DIEs():
                if die.tag == "DW_TAG_typedef":
                    self.types.setdefault(_name(die), die)
                elif die.tag == "DW_TAG_enumerator":
                    self.enum[_name(die)] = die.attributes["DW_AT_const_value"].value

        # The CPU0 tasks and the executor each have a file-static s_runtime.
        symbols = [
            s
            for s in elf.get_section_by_name(".symtab").iter_symbols()
            if s.name == "s_runtime"
        ]
        self.ctx, self.dev = (
            self._runtime_address(symbols, "ecu_runtime_context_t"),
            self._runtime_address(symbols, "vehicle_executor_runtime_t"),
        )

    def _runtime_address(self, symbols, type_name):
        size = self.sz(type_name)
        matches = [s["st_value"] for s in symbols if s["st_size"] == size]
        if len(matches) != 1:
            raise ValueError(
                f"Expected one s_runtime matching {type_name} ({size} bytes)"
            )
        return matches[0]

    def _underlying(self, type_name):
        die = self.types[type_name]
        while die.tag in (
            "DW_TAG_volatile_type",
            "DW_TAG_const_type",
            "DW_TAG_typedef",
        ):
            die = die.get_DIE_from_attribute("DW_AT_type")
        return die

    def fields(self, type_name):
        return {
            _name(x): x.attributes["DW_AT_data_member_location"].value
            for x in self._underlying(type_name).iter_children()
            if "DW_AT_data_member_location" in x.attributes
        }

    def sz(self, type_name):
        return self._underlying(type_name).attributes["DW_AT_byte_size"].value

    def obj(self, type_name, base):
        return {k: base + v for k, v in self.fields(type_name).items()}

    def rd(self, addr, fmt="I"):
        return struct.unpack(
            "<" + fmt, self.cpu.mem_read(addr, struct.calcsize("<" + fmt))
        )[0]

    def w(self, addr, value, fmt="I"):
        self.cpu.mem_write(addr, struct.pack("<" + fmt, value))
