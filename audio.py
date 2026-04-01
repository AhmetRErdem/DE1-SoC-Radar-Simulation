import struct

input_file = r"C:\Users\ahmet\OneDrive\Masaüstü\win\win.raw"
output_file = r"C:\Users\ahmet\OneDrive\Masaüstü\win\win.c"

with open(input_file, "rb") as f:
    data = f.read()

vals = struct.unpack("<" + "i" * (len(data) // 4), data)

with open(output_file, "w", encoding="utf-8") as f:
    f.write("int samples[] = {\n")
    for i, v in enumerate(vals):
        f.write(f"    {v}")
        if i != len(vals) - 1:
            f.write(",")
        f.write("\n")
    f.write("};\n\n")
    f.write(f"int samples_n = {len(vals)};\n")

print("Done:", output_file)
print("Sample count:", len(vals))