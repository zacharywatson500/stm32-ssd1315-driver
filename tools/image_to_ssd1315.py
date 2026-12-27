import sys
from PIL import Image

# Usage: python tools/img_to_ssd1315.py <image_path> [array_name] [threshold]
if len(sys.argv) < 2:
    print("Usage: python tools/img_to_ssd1315.py <image_path> [array_name] [threshold]")
    sys.exit(1)

img_path   = sys.argv[1]
array_name = sys.argv[2] if len(sys.argv) >= 3 else "my_image"
threshold  = int(sys.argv[3]) if len(sys.argv) >= 4 else 128  # 0..255 brightness cutoff

# 1. Open image, convert to grayscale ("L"), and resize to 128x64
img = Image.open(img_path).convert("L").resize((128, 64))
pixels = img.load()

# 2. Pack pixels into SSD1315 horizontal page format (8 pages x 128 columns)
data = []
for page in range(8):          # Page 0 = rows 0..7, Page 1 = rows 8..15, ...
    for x in range(128):       # Left to right
        byte = 0
        for bit in range(8):   # bit 0 = top pixel, bit 7 = bottom pixel
            y = page * 8 + bit
            if pixels[x, y] >= threshold:  # Bright pixel = ON (flip to < to invert)
                byte |= (1 << bit)
        data.append(byte)

# 3. Print C array ready to paste into Src/images.c
print(f"const uint8_t {array_name}[1024] = {{")
for i in range(0, len(data), 16):
    line = ", ".join(f"0x{b:02X}" for b in data[i:i+16])
    print(f"    {line},")
print("};")