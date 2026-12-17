#include "harness.h"

#include <windows.h>

#include <string.h>

#include "rg_mem.h"
#include "rg_png.h"
#include "tests.h"

static uint8_t g_pixels[257 * 93 * 4];
static uint8_t g_encoded[257 * 93 * 4 + 4096];

static void fill_gradient(uint8_t *pixels, uint32_t width, uint32_t height, uint32_t channels)
{
	uint32_t x;
	uint32_t y;

	for (y = 0; y < height; y++) {
		for (x = 0; x < width; x++) {
			uint8_t *pixel = pixels + ((size_t)y * width + x) * channels;

			pixel[0] = (uint8_t)(x * 255u / (width > 1 ? width - 1 : 1));
			pixel[1] = (uint8_t)(y * 255u / (height > 1 ? height - 1 : 1));
			pixel[2] = (uint8_t)((x * 7u + y * 13u) & 0xFFu);
			if (channels == 4) {
				pixel[3] = (uint8_t)(255u - (x + y) % 64u);
			}
		}
	}
}

static bool write_temp_file(char *out_path, size_t capacity, const char *name)
{
	char directory[MAX_PATH];
	int written;

	if (!GetTempPathA(MAX_PATH, directory)) {
		return false;
	}
	written = snprintf(out_path, capacity, "%s%s", directory, name);
	return written > 0 && (size_t)written < capacity;
}

/* --- hand-built PNG for the filter tests --- */

static size_t put_chunk(unsigned char *out, size_t offset, const char *type,
			const unsigned char *data, uint32_t length)
{
	uint32_t crc_bytes;
	int index;

	out[offset + 0] = (unsigned char)(length >> 24);
	out[offset + 1] = (unsigned char)(length >> 16);
	out[offset + 2] = (unsigned char)(length >> 8);
	out[offset + 3] = (unsigned char)length;
	for (index = 0; index < 4; index++) {
		out[offset + 4 + index] = (unsigned char)type[index];
	}
	if (length > 0) {
		memcpy(out + offset + 8, data, length);
	}

	crc_bytes = rg_crc32(out + offset + 4, (size_t)length + 4, 0);
	out[offset + 8 + length + 0] = (unsigned char)(crc_bytes >> 24);
	out[offset + 8 + length + 1] = (unsigned char)(crc_bytes >> 16);
	out[offset + 8 + length + 2] = (unsigned char)(crc_bytes >> 8);
	out[offset + 8 + length + 3] = (unsigned char)crc_bytes;
	return offset + 12 + length;
}

static uint8_t filter_paeth(uint8_t a, uint8_t b, uint8_t c)
{
	int p = (int)a + (int)b - (int)c;
	int pa = p > (int)a ? p - (int)a : (int)a - p;
	int pb = p > (int)b ? p - (int)b : (int)b - p;
	int pc = p > (int)c ? p - (int)c : (int)c - p;

	if (pa <= pb && pa <= pc) {
		return a;
	}
	return pb <= pc ? b : c;
}

/* Applies one PNG filter to an image, producing the filtered scanline stream the
   decoder has to reverse. */
static void build_filtered(const uint8_t *pixels, uint32_t width, uint32_t height,
			   uint32_t channels, uint8_t filter, uint8_t *out)
{
	size_t row_bytes = (size_t)width * channels;
	uint32_t row;

	for (row = 0; row < height; row++) {
		uint8_t *line = out + (size_t)row * (row_bytes + 1);
		size_t index;

		line[0] = filter;
		for (index = 0; index < row_bytes; index++) {
			uint8_t value = pixels[(size_t)row * row_bytes + index];
			uint8_t left = index >= channels
					       ? pixels[(size_t)row * row_bytes + index - channels]
					       : 0;
			uint8_t above = row > 0
						? pixels[(size_t)(row - 1) * row_bytes + index]
						: 0;
			uint8_t upper_left =
				(row > 0 && index >= channels)
					? pixels[(size_t)(row - 1) * row_bytes + index - channels]
					: 0;
			uint8_t predictor = 0;

			switch (filter) {
			case 1:
				predictor = left;
				break;
			case 2:
				predictor = above;
				break;
			case 3:
				predictor = (uint8_t)(((int)left + (int)above) / 2);
				break;
			case 4:
				predictor = filter_paeth(left, above, upper_left);
				break;
			default:
				break;
			}
			line[1 + index] = (uint8_t)(value - predictor);
		}
	}
}

/* Builds a PNG whose IDAT is a fixed-Huffman DEFLATE stream rather than the
   stored blocks our encoder emits. Bits are packed LSB-first, Huffman codes
   MSB-first, so each code is written from its top bit down. */
static void deflate_bits(uint8_t *out, size_t *bit, uint32_t value, int count)
{
	/* Plain header and extra-bit fields: LSB first. */
	int index;

	for (index = 0; index < count; index++) {
		if ((value >> index) & 1u) {
			out[*bit >> 3] |= (uint8_t)(1u << (*bit & 7u));
		}
		(*bit)++;
	}
}

static void deflate_code(uint8_t *out, size_t *bit, uint32_t code, int count)
{
	/* Huffman codes are packed MSB first even though the stream is LSB first. */
	int index;

	for (index = count - 1; index >= 0; index--) {
		if ((code >> index) & 1u) {
			out[*bit >> 3] |= (uint8_t)(1u << (*bit & 7u));
		}
		(*bit)++;
	}
}

static void deflate_fixed_symbol(uint8_t *out, size_t *bit, uint32_t symbol)
{
	if (symbol < 144) {
		deflate_code(out, bit, 0x30u + symbol, 8);
	} else if (symbol < 256) {
		deflate_code(out, bit, 0x190u + (symbol - 144u), 9);
	} else if (symbol < 280) {
		deflate_code(out, bit, symbol - 256u, 7);
	} else {
		deflate_code(out, bit, 0xC0u + (symbol - 280u), 8);
	}
}

static size_t build_fixed_png(uint8_t *out, uint32_t width, uint32_t height)
{
	unsigned char ihdr[13];
	uint8_t stream[256];
	size_t bit = 0;
	size_t stream_size;
	uint32_t adler;
	size_t offset = 0;

	memset(stream, 0, sizeof(stream));
	memcpy(out, (const unsigned char[]){ 137, 80, 78, 71, 13, 10, 26, 10 }, 8);
	offset = 8;

	ihdr[0] = (unsigned char)(width >> 24);
	ihdr[1] = (unsigned char)(width >> 16);
	ihdr[2] = (unsigned char)(width >> 8);
	ihdr[3] = (unsigned char)width;
	ihdr[4] = (unsigned char)(height >> 24);
	ihdr[5] = (unsigned char)(height >> 16);
	ihdr[6] = (unsigned char)(height >> 8);
	ihdr[7] = (unsigned char)height;
	ihdr[8] = 8;
	ihdr[9] = 6; /* RGBA */
	ihdr[10] = 0;
	ihdr[11] = 0;
	ihdr[12] = 0;
	offset = put_chunk(out, offset, "IHDR", ihdr, 13);

	/* zlib header, then one final fixed-Huffman block. */
	stream[0] = 0x78;
	stream[1] = 0x01;
	bit = 2 * 8;
	deflate_bits(stream, &bit, 1, 1); /* BFINAL */
	deflate_bits(stream, &bit, 1, 2); /* BTYPE 01: fixed Huffman */

	/* One zero literal, then 263 zeros as two back-references at distance 1;
	   together they are exactly the 8 rows of (filter byte + 32 pixels). */
	deflate_fixed_symbol(stream, &bit, 0);
	deflate_fixed_symbol(stream, &bit, 285);
	deflate_bits(stream, &bit, 0, 5); /* distance code 0: one byte back */
	deflate_fixed_symbol(stream, &bit, 259);
	deflate_bits(stream, &bit, 0, 5);
	deflate_fixed_symbol(stream, &bit, 256); /* end of block */
	stream_size = (bit + 7) / 8;

	{
		uint8_t raw[8 * 33];

		memset(raw, 0, sizeof(raw));
		adler = rg_adler32(raw, sizeof(raw));
		stream[stream_size++] = (uint8_t)(adler >> 24);
		stream[stream_size++] = (uint8_t)(adler >> 16);
		stream[stream_size++] = (uint8_t)(adler >> 8);
		stream[stream_size++] = (uint8_t)adler;
	}

	offset = put_chunk(out, offset, "IDAT", stream, (uint32_t)stream_size);
	return put_chunk(out, offset, "IEND", NULL, 0);
}

static size_t build_png(uint8_t *out, const uint8_t *filtered, uint32_t filtered_size,
			uint32_t width, uint32_t height, uint8_t color_type)
{
	static const uint8_t signature[8] = { 137, 80, 78, 71, 13, 10, 26, 10 };
	unsigned char ihdr[13];
	unsigned char *zlib_stream;
	size_t zlib_size;
	size_t offset = 0;

	memcpy(out, signature, 8);
	offset = 8;

	ihdr[0] = (unsigned char)(width >> 24);
	ihdr[1] = (unsigned char)(width >> 16);
	ihdr[2] = (unsigned char)(width >> 8);
	ihdr[3] = (unsigned char)width;
	ihdr[4] = (unsigned char)(height >> 24);
	ihdr[5] = (unsigned char)(height >> 16);
	ihdr[6] = (unsigned char)(height >> 8);
	ihdr[7] = (unsigned char)height;
	ihdr[8] = 8; /* bit depth */
	ihdr[9] = color_type;
	ihdr[10] = 0;
	ihdr[11] = 0;
	ihdr[12] = 0;
	offset = put_chunk(out, offset, "IHDR", ihdr, 13);

	/* One stored DEFLATE block is always enough here: the filter test images are
	   a few hundred bytes. */
	zlib_stream = out + offset + 12;
	zlib_size = 0;
	zlib_stream[zlib_size++] = 0x78;
	zlib_stream[zlib_size++] = 0x01;
	zlib_stream[zlib_size++] = 0x01; /* final stored block */
	zlib_stream[zlib_size++] = (unsigned char)(filtered_size & 0xFFu);
	zlib_stream[zlib_size++] = (unsigned char)(filtered_size >> 8);
	zlib_stream[zlib_size++] = (unsigned char)(~filtered_size & 0xFFu);
	zlib_stream[zlib_size++] = (unsigned char)((~filtered_size >> 8) & 0xFFu);
	memcpy(zlib_stream + zlib_size, filtered, filtered_size);
	zlib_size += filtered_size;
	{
		uint32_t adler = rg_adler32(filtered, filtered_size);

		zlib_stream[zlib_size++] = (unsigned char)(adler >> 24);
		zlib_stream[zlib_size++] = (unsigned char)(adler >> 16);
		zlib_stream[zlib_size++] = (unsigned char)(adler >> 8);
		zlib_stream[zlib_size++] = (unsigned char)adler;
	}

	offset = put_chunk(out, offset, "IDAT", zlib_stream, (uint32_t)zlib_size);
	offset = put_chunk(out, offset, "IEND", NULL, 0);
	return offset;
}

RG_TEST(test_png_crc)
{
	uint32_t crc;
	uint32_t adler;

	RG_CHECK_INT(rg_crc32("123456789", 9, 0), 0xCBF43926u);
	RG_CHECK_INT(rg_crc32("", 0, 0), 0u);

	/* Incremental use: feeding the running value back in continues the stream. */
	crc = rg_crc32("1234", 4, 0);
	crc = rg_crc32("56789", 5, crc);
	RG_CHECK_INT(crc, 0xCBF43926u);

	RG_CHECK_INT(rg_adler32("123456789", 9), 0x091E01DEu);
	RG_CHECK_INT(rg_adler32("", 0), 1u);
	adler = rg_adler32("abc", 3);
	RG_CHECK_INT(adler, 0x024D0127u);
}

static bool write_bytes(const char *path, const void *data, size_t size)
{
	HANDLE file;
	DWORD written = 0;
	bool ok;

	file = CreateFileA(path, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
	if (file == INVALID_HANDLE_VALUE) {
		return false;
	}
	ok = WriteFile(file, data, (DWORD)size, &written, NULL) != 0 && written == size;
	CloseHandle(file);
	return ok;
}

/* Locates the single IDAT chunk's payload and its chunk-length field, so the
   tests can inspect the zlib stream directly. */
static bool find_idat(uint8_t *png, size_t size, size_t *out_offset, size_t *out_length,
		      size_t *out_length_field)
{
	size_t offset = 8;

	while (offset + 12 <= size) {
		uint32_t length = ((uint32_t)png[offset] << 24) | ((uint32_t)png[offset + 1] << 16) |
				  ((uint32_t)png[offset + 2] << 8) | (uint32_t)png[offset + 3];

		if (memcmp(png + offset + 4, "IDAT", 4) == 0) {
			*out_offset = offset + 8;
			*out_length = length;
			*out_length_field = offset;
			return true;
		}
		offset += 12 + length;
	}

	return false;
}

RG_TEST(test_png_roundtrip)
{
	char path[MAX_PATH];
	uint8_t single_pixel[4] = { 12, 34, 56, 78 };

	/* 1x1 image through the file path. */
	{
		rg_image image;
		rg_image decoded;

		image.width = 1;
		image.height = 1;
		image.channels = 4;
		image.pixels = single_pixel;

		RG_CHECK(write_temp_file(path, sizeof(path), "rgtests_png_1x1.png"));
		RG_CHECK(rg_png_write_file(path, &image));
		RG_CHECK(rg_png_read_file(path, &decoded));
		RG_CHECK_INT(decoded.width, 1);
		RG_CHECK_INT(decoded.height, 1);
		RG_CHECK_INT(decoded.channels, 4);
		RG_CHECK(decoded.pixels != NULL);
		if (decoded.pixels) {
			RG_CHECK_INT(memcmp(decoded.pixels, single_pixel, 4), 0);
			rg_image_free(&decoded);
		}
		DeleteFileA(path);

		/* The encoded size query matches what the encoder then returns. */
		{
			size_t needed = rg_png_encode(&image, NULL, 0);

			RG_CHECK(needed > 0);
			RG_CHECK_INT(rg_png_encode(&image, g_encoded, needed), needed);
			/* A buffer one byte short is refused rather than overrun. */
			RG_CHECK_INT(rg_png_encode(&image, g_encoded, needed - 1), 0);
		}
	}

	/* 257x93 gradient with alpha: encode into memory, then round-trip through a
	   file, which also exercises the chunk writer on a multi-block stream. */
	{
		rg_image image;
		rg_image decoded;
		size_t needed;

		image.width = 257;
		image.height = 93;
		image.channels = 4;
		image.pixels = g_pixels;
		fill_gradient(g_pixels, 257, 93, 4);

		needed = rg_png_encode(&image, NULL, 0);
		RG_CHECK(needed > 0);
		RG_CHECK(needed < sizeof(g_encoded));
		RG_CHECK_INT(rg_png_encode(&image, g_encoded, sizeof(g_encoded)), needed);

		RG_CHECK(rg_png_decode(g_encoded, needed, &decoded));
		RG_CHECK_INT(decoded.width, 257);
		RG_CHECK_INT(decoded.height, 93);
		RG_CHECK(decoded.pixels != NULL);
		if (decoded.pixels) {
			RG_CHECK_INT(memcmp(decoded.pixels, g_pixels, 257u * 93u * 4u), 0);
			rg_image_free(&decoded);
		}

		RG_CHECK(write_temp_file(path, sizeof(path), "rgtests_png_gradient.png"));
		RG_CHECK(rg_png_write_file(path, &image));
		RG_CHECK(rg_png_read_file(path, &decoded));
		RG_CHECK_INT(decoded.width, 257);
		RG_CHECK(decoded.pixels != NULL);
		if (decoded.pixels) {
			RG_CHECK_INT(memcmp(decoded.pixels, g_pixels, 257u * 93u * 4u), 0);
			rg_image_free(&decoded);
		}
		DeleteFileA(path);

		/* The same image without alpha encodes as RGB and comes back as RGB. */
		image.channels = 3;
		needed = rg_png_encode(&image, NULL, 0);
		RG_CHECK_INT(rg_png_encode(&image, g_encoded, sizeof(g_encoded)), needed);
		RG_CHECK(rg_png_decode(g_encoded, needed, &decoded));
		RG_CHECK_INT(decoded.channels, 3);
		if (decoded.pixels) {
			RG_CHECK_INT(memcmp(decoded.pixels, g_pixels, 257u * 93u * 3u), 0);
			rg_image_free(&decoded);
		}
	}

	/* The zlib stream must end with an Adler-32 that matches the unfiltered
	   scanlines exactly as a reader reconstructs them. The image is capture sized
	   on purpose: a row longer than about 8 KB is what makes an accumulator
	   without periodic modulo runs overflow, and that is invisible at small sizes. */
	{
		static uint8_t wide_pixels[2560 * 4 * 4];
		static uint8_t wide_encoded[2560 * 4 * 4 + 4096];
		static uint8_t wide_raw[4 * (2560 * 4 + 1)];
		rg_image wide;
		size_t wide_size;
		size_t idat_offset = 0;
		size_t idat_length = 0;
		size_t length_field = 0;
		uint32_t declared;
		uint32_t computed;
		size_t stride = 2560u * 4u + 1;
		size_t index;

		/* Bright values, so the running sum grows as fast as it can. */
		for (index = 0; index < sizeof(wide_pixels); index++) {
			wide_pixels[index] = (uint8_t)(200u + (index % 56u));
		}

		wide.width = 2560;
		wide.height = 4;
		wide.channels = 4;
		wide.pixels = wide_pixels;

		wide_size = rg_png_encode(&wide, NULL, 0);
		RG_CHECK(wide_size > 0);
		RG_CHECK(wide_size < sizeof(wide_encoded));
		RG_CHECK_INT(rg_png_encode(&wide, wide_encoded, sizeof(wide_encoded)), wide_size);

		RG_CHECK(find_idat(wide_encoded, wide_size, &idat_offset, &idat_length,
				   &length_field));
		RG_CHECK(idat_length > 4);
		if (idat_length > 4) {
			declared =
				((uint32_t)wide_encoded[idat_offset + idat_length - 4] << 24) |
				((uint32_t)wide_encoded[idat_offset + idat_length - 3] << 16) |
				((uint32_t)wide_encoded[idat_offset + idat_length - 2] << 8) |
				(uint32_t)wide_encoded[idat_offset + idat_length - 1];

			for (index = 0; index < 4; index++) {
				wide_raw[index * stride] = 0;
				memcpy(wide_raw + index * stride + 1, wide_pixels + index * 2560u * 4u,
				       2560u * 4u);
			}
			computed = rg_adler32(wide_raw, sizeof(wide_raw));
			RG_CHECK_INT(declared, computed);

			/* Corrupting the checksum alone, with the chunk CRC repaired so only the
			   Adler-32 can reject it, must fail the decode. */
			{
				rg_image corrupt;

				wide_encoded[idat_offset + idat_length - 1] ^= 0x01u;
				{
					uint32_t crc = rg_crc32(wide_encoded + length_field + 4,
								idat_length + 4, 0);

					wide_encoded[idat_offset + idat_length + 0] =
						(uint8_t)(crc >> 24);
					wide_encoded[idat_offset + idat_length + 1] =
						(uint8_t)(crc >> 16);
					wide_encoded[idat_offset + idat_length + 2] =
						(uint8_t)(crc >> 8);
					wide_encoded[idat_offset + idat_length + 3] = (uint8_t)crc;
				}
				RG_CHECK(!rg_png_decode(wide_encoded, wide_size, &corrupt));

				/* The same corruption through the file reader, which is how a
				   screenshot is actually inspected when it comes back. */
				{
					char corrupt_path[MAX_PATH];

					RG_CHECK(write_temp_file(corrupt_path, sizeof(corrupt_path),
								 "rgtests_png_bad_adler.png"));
					RG_CHECK(write_bytes(corrupt_path, wide_encoded, wide_size));
					RG_CHECK(!rg_png_read_file(corrupt_path, &corrupt));
					DeleteFileA(corrupt_path);
				}
			}
		}
	}

	/* Hand-built 8x8 image with each PNG filter type, to prove the decoder
	   reverses filters that our own encoder never emits. */
	{
		uint8_t pixels[8 * 8 * 4];
		uint8_t filtered[8 * (8 * 4 + 1)];
		uint8_t png[1024];
		uint32_t x;
		uint32_t y;
		int filter;

		for (y = 0; y < 8; y++) {
			for (x = 0; x < 8; x++) {
				uint8_t *pixel = pixels + (y * 8 + x) * 4;

				pixel[0] = (uint8_t)(x * 31u + y * 7u);
				pixel[1] = (uint8_t)(y * 37u + x * 3u);
				pixel[2] = (uint8_t)(x * y * 5u);
				pixel[3] = (uint8_t)(255u - x * 9u);
			}
		}

		for (filter = 0; filter <= 4; filter++) {
			rg_image decoded;
			size_t size;

			build_filtered(pixels, 8, 8, 4, (uint8_t)filter, filtered);
			size = build_png(png, filtered, (uint32_t)sizeof(filtered), 8, 8, 6);

			RG_CHECK(rg_png_decode(png, size, &decoded));
			RG_CHECK_INT(decoded.channels, 4);
			if (decoded.pixels) {
				RG_CHECK_INT(memcmp(decoded.pixels, pixels, sizeof(pixels)), 0);
				rg_image_free(&decoded);
			}

			/* A flipped CRC must be rejected, not decoded into garbage. */
			png[29] ^= 0xFFu;
			RG_CHECK(!rg_png_decode(png, size, &decoded));
			png[29] ^= 0xFFu;

			/* So must a truncated file. */
			RG_CHECK(!rg_png_decode(png, size / 2, &decoded));
		}

		/* Invalid filter byte is rejected. */
		build_filtered(pixels, 8, 8, 4, 0, filtered);
		filtered[0] = 9;
		{
			rg_image decoded;
			size_t size = build_png(png, filtered, (uint32_t)sizeof(filtered), 8, 8, 6);

			/* The zlib adler still matches, so this fails on the filter byte. */
			RG_CHECK(!rg_png_decode(png, size, &decoded));
		}
	}

	/* Fixed-Huffman DEFLATE: the encoder never writes these blocks, so the
	   decoder's other path needs its own case. Deck: a zero filter byte and 263
	   zero pixels, which decode to an all-zero 8x8 RGBA image. */
	{
		uint8_t png[1024];
		rg_image decoded;
		size_t size = build_fixed_png(png, 8, 8);
		int clean = 1;
		size_t index;

		RG_CHECK(rg_png_decode(png, size, &decoded));
		RG_CHECK_INT(decoded.width, 8);
		RG_CHECK_INT(decoded.height, 8);
		RG_CHECK_INT(decoded.channels, 4);
		if (decoded.pixels) {
			for (index = 0; index < 8u * 8u * 4u; index++) {
				if (decoded.pixels[index] != 0) {
					clean = 0;
				}
			}
			RG_CHECK(clean);
			rg_image_free(&decoded);
		}
	}

	/* Not a PNG at all. */
	{
		rg_image decoded;

		RG_CHECK(!rg_png_decode("not a png file at all", 21, &decoded));
		RG_CHECK(!rg_png_read_file("Z:\\definitely\\missing.png", &decoded));
		RG_CHECK(decoded.pixels == NULL);
	}
}
