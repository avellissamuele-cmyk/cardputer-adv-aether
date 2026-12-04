#pragma once
#include <stddef.h>
#include <stdint.h>

namespace IrDecoder {

// Decode alternating [markUs, spaceUs, markUs...] IR bursts (NEC/NEC-Ext/Samsung/Sony SIRC/RC5/RAW)
bool decodePulseFrame(const uint16_t* dur, size_t count,
                      char* outLabel, size_t labelSize,
                      char* outCode,  size_t codeSize,
                      char* outProto, size_t protoSize,
                      bool& outIsRepeat);

} // namespace IrDecoder
