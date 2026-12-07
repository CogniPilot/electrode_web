# MAVLink message tables (generated, MIT)

These files are mavgen's TypeScript output for the MAVLink `common` message set. MAVLink's generator is LGPL, and
the code it generates is MIT-licensed; nothing from the generator or its runtime library is in this repository.

- Generator: pymavlink 2.4.47, `mavgen.py --lang=TypeScript --wire-protocol=2.0`
- Input: pymavlink 2.4.47's `dialects/v20/common.xml`, sha256 `12a1327dd4ecba6398d29d238a39319124aadabaca6fff3552ebffdf053e7c6c`
- Kept: the 15 message classes electrode reads or sends (`messages/`) and the enums they import (`enums/`).

Two edits to the output, both mechanical:

1. Each message's `import ... from 'node-mavlink'` points at `../../../mavlink/runtime` instead. mavgen's output
   expects the node-mavlink runtime (LGPL) for decoding; `src/mavlink/runtime.ts` (Apache-2.0) does that here.
2. In `enums/mav-cmd.ts`, description lines that mavgen wrote as bare continuation lines inside the enum (which is not
   valid TypeScript) are turned into `//` comments.

The generated tables give array fields only their element type. `ARRAY_LENGTHS` in `src/mavlink/runtime.ts` adds the
lengths, and `runtime.test.ts` recomputes every message's CRC_EXTRA from table plus lengths (CRC_EXTRA covers each
array length) and compares it with the generated value.

To regenerate (by hand, outside CI): in a scratch Python environment `pip install pymavlink==<version>`, run the
command above into an empty directory, copy the same messages and the enums they import, and repeat the two edits.
Update the version and sha256 here and run `npm run test`.
