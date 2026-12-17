#ifndef RG_CORE_PNG_H
#define RG_CORE_PNG_H

/* PNG writer and reader, written here rather than vendored, because screenshots
 * are a deliverable and the project ships no third-party code.
 *
 * Encoding is real PNG: 8-bit RGB or RGBA, stored (uncompressed) DEFLATE blocks
 * with correct adler32/zlib framing, CRC32 per chunk. That keeps the writer ~200
 * lines, deterministic, and free of an entropy coder we would have to debug
 * later; a 1440p frame lands around 8-12 MB, which is fine for screenshots.
 * Decoding supports the same subset (stored and fixed-Huffman blocks, filter
 * types 0-4) so the tests can round-trip.
 *
 * Both are pure CPU code: no window, no device, testable headless.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
	uint32_t width;
	uint32_t height;
	/* Pixel bytes, tightly packed, in RGBA order regardless of channel count. */
	uint8_t *pixels;
	uint32_t channels; /* 3 or 4 */
} rg_image;

/* Writes an 8-bit RGBA image; alpha is dropped when channels == 3. */
bool rg_png_write_file(const char *path, const rg_image *image);
/* Encodes into caller memory. Returns the byte count, or 0 when the buffer is
   too small. Query the needed size with width 0. */
size_t rg_png_encode(const rg_image *image, void *buffer, size_t buffer_size);

/* Reads back what rg_png_write_file produced (8-bit RGB/RGBA, all filters).
   The pixel buffer is allocated with rg_malloc; the caller frees it. */
bool rg_png_read_file(const char *path, rg_image *out_image);
bool rg_png_decode(const void *data, size_t size, rg_image *out_image);
void rg_image_free(rg_image *image);

/* Exposed for the tests and for anyone hashing pixels. */
uint32_t rg_crc32(const void *data, size_t size, uint32_t seed);
uint32_t rg_adler32(const void *data, size_t size);

#endif
