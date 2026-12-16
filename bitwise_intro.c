#include <stdio.h>

int main() {
    unsigned char reg = 0b00000001; // Bit 0 ON
    reg |= (1 << 3);                // Turn Bit 3 ON
    printf("Register value: 0x%X\n", reg);
    return 0;
}
