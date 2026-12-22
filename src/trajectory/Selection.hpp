#pragma once
#include "streams/CsvReader.hpp"
namespace studio::trajectory {
mono::J compareKnots(const ImuChannel &, mono::Job &);
}
