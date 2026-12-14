/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2022, Ideas on Board Oy
 *
 * SDL YUV Textures
 */

#pragma once

#include "sdl_texture.h"

class SDLTextureNV : public SDLTexture
{
public:
	SDLTextureNV(const SDL_Rect &rect, SDL_PixelFormat pixelFormat, unsigned int stride);
	void update(std::span<const std::span<const uint8_t>> data) override;
};

class SDLTextureYUV : public SDLTexture
{
public:
	SDLTextureYUV(const SDL_Rect &rect, SDL_PixelFormat pixelFormat, unsigned int stride);
	void update(std::span<const std::span<const uint8_t>> data) override;
};
