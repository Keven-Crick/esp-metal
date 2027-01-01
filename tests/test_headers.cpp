// SPDX-License-Identifier: MIT OR Apache-2.0
#include "ebm_common.h"
#include "ebm_whoami.h"
#include "ebm_capture.h"
#include "ebm_codec.h"
#include "ebm_usb.h"

int main() {
    auto volatile describe = &ebm_whoami_json;
    auto volatile capture = &ebm_ring_init;
    auto volatile encode = &ebm_rice;
    auto volatile send = &ebm_jtag_send;
    return !(describe && capture && encode && send);
}
