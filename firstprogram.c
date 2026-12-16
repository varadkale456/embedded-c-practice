#include <stdio.h>

int main() {
    unsigned char status_reg = 0b00001010; // Bits 1 and 3 ON
    status_reg ^= (1 << 1);                // Toggle Bit 1 OFF
    printf("Updated Status Register: 0x%X\n", status_reg);
    return 0;
}