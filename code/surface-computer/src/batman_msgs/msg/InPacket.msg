uint8 header
uint32 time
float32 axis1
float32 axis2
float32 axis3
uint16 buttons_mask
uint32 sync

# Notes:
# header: 0x02 expected on wire
# time: milliseconds since device start
# axis*: floating-point servo axes
# buttons_mask: bit i -> button i
# sync: 32-bit sync field
