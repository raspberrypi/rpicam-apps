/* SPDX-License-Identifier: BSD-2-Clause */
/*
 * Copyright (C) 2021, Raspberry Pi (Trading) Ltd.
 *
 * stream_info.hpp - structure holding details about a libcamera Stream.
 */
#pragma once

#include <optional>
#include <stdexcept>
#include <vector>

#include <libcamera/color_space.h>
#include <libcamera/formats.h>
#include <libcamera/pixel_format.h>

struct StreamInfo
{
	StreamInfo() : width(0), height(0), stride(0)
	{
	}
	unsigned int width;
	unsigned int height;
	unsigned int stride;
	libcamera::PixelFormat pixel_format;
	std::optional<libcamera::ColorSpace> colour_space;
};

struct PlaneLayout
{
	unsigned int offset;
	unsigned int stride;
};

// Return the offset and stride of each plane of a single-buffer 4:2:0 YUV image
// (YUV420 or NV12), with the planes packed contiguously after one another.
inline std::vector<PlaneLayout> GetYuvPlaneLayout(StreamInfo const &info)
{
	const unsigned int y_size = info.stride * info.height;

	if (info.pixel_format == libcamera::formats::YUV420)
		return { { 0, info.stride },
				 { y_size, info.stride / 2 },
				 { y_size + (info.stride / 2) * (info.height / 2), info.stride / 2 } };
	else if (info.pixel_format == libcamera::formats::NV12)
		return { { 0, info.stride }, { y_size, info.stride } };

	throw std::runtime_error("unsupported YUV pixel format " + info.pixel_format.toString());
}
