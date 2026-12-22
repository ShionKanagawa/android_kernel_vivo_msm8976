/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Helpers for decoding 32-bit mixer arrays written by the prebuilt QTI
 * audio HAL through tinyalsa.
 */
#ifndef __MSM_MIXER_ARRAY_H
#define __MSM_MIXER_ARRAY_H

#include <linux/types.h>
#include <linux/stddef.h>
#include <sound/core.h>

static inline bool msm_mixer_native_value_valid(unsigned long val,
						unsigned long native_max)
{
	if (val <= native_max)
		return true;
	if (native_max > 0xffffffffUL)
		return false;
	/* Native userspace callers may pass sign-extended 32-bit values. */
	return (unsigned long)(long)(s32)(u32)val == val;
}

static inline bool msm_mixer_args_look_packed(
		struct snd_ctl_elem_value *ucontrol, int count,
		unsigned long native_max)
{
	int i;

	if (sizeof(long) <= sizeof(u32))
		return false;

	for (i = 0; i < count; i++) {
		if (!msm_mixer_native_value_valid(
				(unsigned long)ucontrol->value.integer.value[i],
				native_max))
			return true;
	}
	return false;
}

/*
 * The prebuilt 64-bit QTI audio HAL passes 32-bit int arrays to
 * tinyalsa's mixer_ctl_set_array(), which copies each element using
 * sizeof(long) (8 bytes on arm64). Two 32-bit arguments therefore end up
 * packed into each 64-bit snd_ctl_elem_value slot and the native layout
 * reads corrupted values. Decode the packed layout when native slots fall
 * outside the control's range.
 */
static inline void msm_mixer_parse_u32_args(
		struct snd_ctl_elem_value *ucontrol, int count,
		unsigned long native_max, u32 *out)
{
	const u32 *packed = (const u32 *)ucontrol->value.integer.value;
	int max_count = sizeof(ucontrol->value.integer.value) /
			sizeof(ucontrol->value.integer.value[0]);
	bool packed_layout;
	int i;

	if (count <= 0)
		return;
	if (count > max_count)
		count = max_count;

	packed_layout = msm_mixer_args_look_packed(ucontrol, count, native_max);
	for (i = 0; i < count; i++) {
		if (packed_layout)
			out[i] = packed[i];
		else
			out[i] = (u32)ucontrol->value.integer.value[i];
	}
}

static inline void msm_mixer_parse_long_args(
		struct snd_ctl_elem_value *ucontrol, int count,
		unsigned long native_max, long *out)
{
	const u32 *packed = (const u32 *)ucontrol->value.integer.value;
	int max_count = sizeof(ucontrol->value.integer.value) /
			sizeof(ucontrol->value.integer.value[0]);
	bool packed_layout;
	int i;

	if (count <= 0)
		return;
	if (count > max_count)
		count = max_count;

	packed_layout = msm_mixer_args_look_packed(ucontrol, count, native_max);
	for (i = 0; i < count; i++) {
		if (packed_layout)
			out[i] = (long)(s32)packed[i];
		else
			out[i] = ucontrol->value.integer.value[i];
	}
}

#endif /* __MSM_MIXER_ARRAY_H */
