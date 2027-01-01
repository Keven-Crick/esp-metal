/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Timing build of the Rice kernel: prediction only. */
#define ebm_rice_groups_s3 rice_predict_only
#define RICE_STOP 1
#include "../dsp/rice_pie_s3.S"
