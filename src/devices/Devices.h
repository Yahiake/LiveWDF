#pragma once

#include "devices/Bjt.h"
#include "devices/Device.h"
#include "devices/Diode.h"
#include "devices/Jfet.h"
#include "devices/Mosfet.h"
#include "devices/OpAmp.h"
#include "devices/Pentode.h"
#include "devices/Triode.h"

namespace wdf {

/// Every kind on the definition path; a new kind is one line here.
using Devices = DeviceList<JfetDevice, MosfetDevice, BjtDevice, DiodeDevice, TriodeDevice, PentodeDevice,
                           OpAmpDevice>;

}  // namespace wdf
