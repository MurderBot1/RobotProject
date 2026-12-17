#include "rg_png.h"

#include <windows.h>

#include <string.h>

#include "rg_mem.h"

/* PNG writer and reader with no third-party padding: the encoder emits stored
 * DEFLATE blocks (valid, deterministic, ~200 lines) and the decoder understands
 * exactly what the encoder produces plus fixed-Huffman blocks and every PNG
 * filter type, which is what makes the round-trip test meaningful. */

#define RG_PNG_SIGNATURE_SIZE 8u
#define RG_PNG_IHDR_SIZE 13u
#define RG_PNG_MAX_STORED 65535u

/* The filter byte the encoder writes in front of every scanline. */
static const unsigned char RG_PNG_FILTER_NONE = 0;

static const unsigned char RG_PNG_SIGNATURE[RG_PNG_SIGNATURE_SIZE] = { 137, 80, 78, 71,
								     13,  10, 26, 10 };

/* --- checksums --- */

static void rg_crc32_build(uint32_t *table)
{
	uint32_t n;

	for (n = 0; n < 256; n++) {
		uint32_t value = n;
		int bit;

		for (bit = 0; bit < 8; bit++) {
			value = (value & 1u) ? 0xEDB88320u ^ (value >> 1) : value >> 1;
		}
		table[n] = value;
	}
}

uint32_t rg_crc32(const void *data, size_t size, uint32_t seed)
{
	uint32_t table[256];
	const unsigned char *bytes = (const unsigned char *)data;
	uint32_t crc = seed ^ 0xFFFFFFFFu;
	size_t index;

	rg_crc32_build(table);
	for (index = 0; index < size; index++) {
		crc = table[(crc ^ bytes[index]) & 0xFFu] ^ (crc >> 8);
	}
	return crc ^ 0xFFFFFFFFu;
}

/* Folds a byte range into a running Adler-32 state. 5552 is the largest run that
   cannot overflow b before the modulo, so every caller can feed arbitrary slices
   without worrying about the width of the accumulator. The encoder and
   rg_adler32 share this, so the checksum the writer emits and the one the reader
   verifies can never drift apart. */
static void rg_adler_fold(uint32_t *a, uint32_t *b, const void *data, size_t size)
{
	const unsigned char *bytes = (const unsigned char *)data;
	size_t index = 0;

	while (index < size) {
		size_t run = size - index;

		if (run > 5552) {
			run = 5552;
		}
		while (run-- > 0) {
			*a += bytes[index++];
			*b += *a;
		}
		*a %= 65521u;
		*b %= 65521u;
	}
}

uint32_t rg_adler32(const void *data, size_t size)
{
	uint32_t a = 1;
	uint32_t b = 0;

	rg_adler_fold(&a, &b, data, size);
	return (b << 16) | a;
}

/* --- writer --- */

typedef struct {
	unsigned char *data;
	size_t capacity;
	size_t offset;
} rg_writer;

static void rg_writer_bytes(rg_writer *writer, const void *source, size_t size)
{
	if (writer->offset + size > writer->capacity) {
		writer->offset = writer->capacity + 1;
		return;
	}
	memcpy(writer->data + writer->offset, source, size);
	writer->offset += size;
}

static void rg_writer_byte(rg_writer *writer, unsigned char value)
{
	rg_writer_bytes(writer, &value, 1);
}

static void rg_writer_u32_be(rg_writer *writer, uint32_t value)
{
	unsigned char bytes[4];

	bytes[0] = (unsigned char)(value >> 24);
	bytes[1] = (unsigned char)(value >> 16);
	bytes[2] = (unsigned char)(value >> 8);
	bytes[3] = (unsigned char)value;
	rg_writer_bytes(writer, bytes, 4);
}

static void rg_writer_u16_le(rg_writer *writer, uint16_t value)
{
	unsigned char bytes[2];

	bytes[0] = (unsigned char)(value & 0xFFu);
	bytes[1] = (unsigned char)(value >> 8);
	rg_writer_bytes(writer, bytes, 2);
}

static void rg_writer_chunk_start(rg_writer *writer, const char *type, uint32_t length)
{
	rg_writer_u32_be(writer, length);
	rg_writer_bytes(writer, type, 4);
}

static void rg_writer_chunk_crc(rg_writer *writer, size_t type_offset, size_t data_length)
{
	uint32_t crc = rg_crc32(writer->data + type_offset, data_length + 4, 0);

	rg_writer_u32_be(writer, crc);
}

static size_t rg_png_raw_size(uint32_t width, uint32_t height, uint32_t channels)
{
	return (size_t)height * ((size_t)width * channels + 1);
}

static size_t rg_png_stream_size(size_t raw_size)
{
	size_t blocks = (raw_size + RG_PNG_MAX_STORED - 1) / RG_PNG_MAX_STORED;

	if (blocks == 0) {
		blocks = 1;
	}
	/* zlib header, per-block stored header, the data itself, adler32. */
	return 2 + blocks * 5 + raw_size + 4;
}

static size_t rg_png_encoded_size(uint32_t width, uint32_t height, uint32_t channels)
{
	size_t raw = rg_png_raw_size(width, height, channels);

	return RG_PNG_SIGNATURE_SIZE + 12 + RG_PNG_IHDR_SIZE + 12 + rg_png_stream_size(raw) + 12;
}

size_t rg_png_encode(const rg_image *image, void *buffer, size_t buffer_size)
{
	uint32_t channels;
	uint32_t color_type;
	size_t raw_size;
	size_t total;
	rg_writer writer;
	size_t type_offset;
	size_t stream_start;

	if (!image || image->width == 0 || image->height == 0 || !image->pixels) {
		return 0;
	}
	if (image->channels != 3 && image->channels != 4) {
		return 0;
	}
	if ((size_t)image->width > (SIZE_MAX / 4) / image->height) {
		return 0;
	}

	channels = image->channels;
	color_type = channels == 4 ? 6u : 2u;
	raw_size = rg_png_raw_size(image->width, image->height, channels);
	total = rg_png_encoded_size(image->width, image->height, channels);

	if (rg_png_stream_size(raw_size) > 0xFFFFFFFFu) {
		/* An IDAT chunk length is a 32-bit field; anything larger cannot be
		   expressed, so refuse instead of writing a truncated header. */
		return 0;
	}
	if (!buffer) {
		return total;
	}
	if (buffer_size < total) {
		return 0;
	}

	writer.data = (unsigned char *)buffer;
	writer.capacity = buffer_size;
	writer.offset = 0;

	rg_writer_bytes(&writer, RG_PNG_SIGNATURE, RG_PNG_SIGNATURE_SIZE);

	type_offset = writer.offset + 4;
	rg_writer_chunk_start(&writer, "IHDR", RG_PNG_IHDR_SIZE);
	rg_writer_u32_be(&writer, image->width);
	rg_writer_u32_be(&writer, image->height);
	rg_writer_byte(&writer, 8); /* bit depth */
	rg_writer_byte(&writer, (unsigned char)color_type);
	rg_writer_byte(&writer, 0); /* deflate */
	rg_writer_byte(&writer, 0); /* adaptive filtering */
	rg_writer_byte(&writer, 0); /* no interlace */
	rg_writer_chunk_crc(&writer, type_offset, RG_PNG_IHDR_SIZE);

	type_offset = writer.offset + 4;
	rg_writer_chunk_start(&writer, "IDAT", (uint32_t)rg_png_stream_size(raw_size));
	stream_start = writer.offset;

	/* zlib header: deflate, 32K window, no dictionary, default compression. */
	rg_writer_byte(&writer, 0x78);
	rg_writer_byte(&writer, 0x01);

	{
		/* The unfiltered stream is the pixels with one filter byte per scanline in
		   front. It is never materialised as a whole: each stored block copies the
		   slice it needs straight out of the image and folds those bytes into the
		   running Adler-32, so a screenshot costs one buffer instead of two. */
		size_t row_bytes = (size_t)image->width * channels;
		size_t stride = row_bytes + 1;
		size_t consumed = 0;
		uint32_t adler_a = 1;
		uint32_t adler_b = 0;

		while (consumed < raw_size) {
			size_t length = raw_size - consumed;
			size_t remaining;
			size_t offset;

			if (length > RG_PNG_MAX_STORED) {
				length = RG_PNG_MAX_STORED;
			}
			remaining = length;
			offset = consumed;

			/* Stored block header: BFINAL, BTYPE 00, then the length pair. It
			   starts on a byte boundary because the previous block ended on one. */
			rg_writer_byte(&writer, consumed + length == raw_size ? 0x01 : 0x00);
			rg_writer_u16_le(&writer, (uint16_t)length);
			rg_writer_u16_le(&writer, (uint16_t)~length);

			while (remaining > 0) {
				size_t row = offset / stride;
				size_t within = offset % stride;
				size_t take;

				if (within == 0) {
					rg_writer_byte(&writer, 0);
					rg_adler_fold(&adler_a, &adler_b,
						      &RG_PNG_FILTER_NONE, 1);
					offset++;
					remaining--;
					continue;
				}

				take = stride - within;
				if (take > remaining) {
					take = remaining;
				}
				rg_writer_bytes(&writer,
						image->pixels + row * row_bytes + (within - 1), take);
				rg_adler_fold(&adler_a, &adler_b,
					      image->pixels + row * row_bytes + (within - 1), take);

				offset += take;
				remaining -= take;
			}

			consumed += length;
		}

		rg_writer_u32_be(&writer, (adler_b << 16) | adler_a);
	}

	rg_writer_chunk_crc(&writer, type_offset, writer.offset - stream_start);

	type_offset = writer.offset + 4;
	rg_writer_chunk_start(&writer, "IEND", 0);
	rg_writer_chunk_crc(&writer, type_offset, 0);

	return writer.offset;
}

/* --- file helpers --- */

static bool rg_png_utf8_to_wide(const char *path, wchar_t *out, size_t capacity)
{
	int written;

	if (!path || capacity == 0) {
		return false;
	}
	written = MultiByteToWideChar(CP_UTF8, 0, path, -1, out, (int)capacity);
	return written > 0;
}

bool rg_png_write_file(const char *path, const rg_image *image)
{
	wchar_t wide_path[512];
	size_t needed;
	unsigned char *bytes;
	HANDLE file;
	DWORD written = 0;
	bool ok;

	if (!rg_png_utf8_to_wide(path, wide_path, sizeof(wide_path) / sizeof(wide_path[0]))) {
		return false;
	}

	needed = rg_png_encode(image, NULL, 0);
	if (needed == 0) {
		return false;
	}

	bytes = rg_malloc(needed);
	if (!bytes) {
		return false;
	}

	if (rg_png_encode(image, bytes, needed) != needed) {
		rg_free(bytes);
		return false;
	}

	file = CreateFileW(wide_path, GENERIC_WRITE, 0, NULL, CREATE_ALWAYS,
			   FILE_ATTRIBUTE_NORMAL, NULL);
	if (file == INVALID_HANDLE_VALUE) {
		rg_free(bytes);
		return false;
	}

	ok = WriteFile(file, bytes, (DWORD)needed, &written, NULL) != 0 && written == needed;
	CloseHandle(file);
	rg_free(bytes);
	return ok;
}

/* --- inflate --- */

typedef struct {
	const unsigned char *data;
	size_t size;
	size_t bit;
	bool error;
} rg_bitreader;

static uint32_t rg_bits(rg_bitreader *reader, uint32_t count)
{
	uint32_t value = 0;
	uint32_t index;

	for (index = 0; index < count; index++) {
		size_t byte_index = reader->bit >> 3;
		uint32_t bit_index = (uint32_t)(reader->bit & 7u);

		if (byte_index >= reader->size) {
			reader->error = true;
			return 0;
		}
		value |= (uint32_t)((reader->data[byte_index] >> bit_index) & 1u) << index;
		reader->bit++;
	}

	return value;
}

/* Canonical Huffman table: how many codes of each length, and the symbols in
   code order. Decoding walks the length classes in canonical order, which is
   short enough (at most 15 bits) to do without a lookup table. */
typedef struct {
	uint16_t counts[16];
	uint16_t symbols[288];
} rg_huffman;

static bool rg_huffman_build(rg_huffman *table, const uint8_t *lengths, uint32_t count)
{
	uint16_t offsets[16];
	uint32_t symbol;
	int left = 1;
	int length;

	memset(table->counts, 0, sizeof(table->counts));
	for (symbol = 0; symbol < count; symbol++) {
		table->counts[lengths[symbol]]++;
	}

	for (length = 1; length < 16; length++) {
		left <<= 1;
		left -= table->counts[length];
		if (left < 0) {
			return false;
		}
	}

	offsets[1] = 0;
	for (length = 1; length < 15; length++) {
		offsets[length + 1] = (uint16_t)(offsets[length] + table->counts[length]);
	}
	for (symbol = 0; symbol < count; symbol++) {
		if (lengths[symbol] != 0) {
			table->symbols[offsets[lengths[symbol]]++] = (uint16_t)symbol;
		}
	}

	return true;
}

static int rg_huffman_decode(rg_bitreader *reader, const rg_huffman *table)
{
	int code = 0;
	int first = 0;
	int index = 0;
	int length;

	for (length = 1; length < 16; length++) {
		int count;

		code |= (int)rg_bits(reader, 1);
		count = table->counts[length];
		if (code - first < count) {
			return table->symbols[index + (code - first)];
		}
		index += count;
		first = (first + count) << 1;
		code <<= 1;
	}

	return -1;
}

static const uint16_t RG_LENGTH_BASE[29] = { 3,  4,  5,	 6,  7,  8,  9,	 10, 11,  13,
					     15, 17, 19, 23, 27, 31, 35, 43, 51,  59,
					     67, 83, 99, 115, 131, 163, 195, 227, 258 };
static const uint8_t RG_LENGTH_EXTRA[29] = { 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
					     2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0 };
static const uint16_t RG_DISTANCE_BASE[30] = { 1,	2,	3,	4,	5,	7,
					       9,	13,	17,	25,	33,	49,
					       65,	97,	129,	193,	257,	385,
					       513,	769,	1025,	1537,	2049,	3073,
					       4097,	6145,	8193,	12289,	16385,	24577 };
static const uint8_t RG_DISTANCE_EXTRA[30] = { 0, 0, 0, 0, 1, 1, 2,	 2,  3,	 3,
					       4, 4, 5, 5, 6, 6, 7,	 7,  8,	 8,
					       9, 9, 10, 10, 11, 11, 12, 12, 13, 13 };

static bool rg_fixed_tables(rg_huffman *literal, rg_huffman *distance)
{
	uint8_t lengths[288];
	uint32_t symbol;

	for (symbol = 0; symbol < 144; symbol++) {
		lengths[symbol] = 8;
	}
	for (; symbol < 256; symbol++) {
		lengths[symbol] = 9;
	}
	for (; symbol < 280; symbol++) {
		lengths[symbol] = 7;
	}
	for (; symbol < 288; symbol++) {
		lengths[symbol] = 8;
	}

	if (!rg_huffman_build(literal, lengths, 288)) {
		return false;
	}

	for (symbol = 0; symbol < 30; symbol++) {
		lengths[symbol] = 5;
	}
	return rg_huffman_build(distance, lengths, 30);
}

static bool rg_inflate_stream(rg_bitreader *reader, unsigned char *output, size_t output_size,
			      size_t *out_written)
{
	size_t written = 0;
	rg_huffman literal;
	rg_huffman distance;
	bool have_fixed = false;

	for (;;) {
		uint32_t last = rg_bits(reader, 1);
		uint32_t type = rg_bits(reader, 2);

		if (reader->error) {
			return false;
		}

		if (type == 0) {
			uint32_t length;
			uint32_t inverse;
			size_t byte_offset;

			reader->bit = (reader->bit + 7u) & ~(size_t)7u;
			length = rg_bits(reader, 16);
			inverse = rg_bits(reader, 16);
			if (reader->error || (length ^ 0xFFFFu) != inverse) {
				return false;
			}

			byte_offset = reader->bit >> 3;
			if (byte_offset + length > reader->size || written + length > output_size) {
				return false;
			}
			memcpy(output + written, reader->data + byte_offset, length);
			reader->bit += (size_t)length * 8u;
			written += length;
		} else if (type == 1) {
			if (!have_fixed) {
				if (!rg_fixed_tables(&literal, &distance)) {
					return false;
				}
				have_fixed = true;
			}

			for (;;) {
				int symbol = rg_huffman_decode(reader, &literal);

				if (symbol < 0) {
					return false;
				}
				if (symbol < 256) {
					if (written >= output_size) {
						return false;
					}
					output[written++] = (unsigned char)symbol;
					continue;
				}
				if (symbol == 256) {
					break;
				}

				symbol -= 257;
				if (symbol >= 29) {
					return false;
				}
				{
					uint32_t length =
						RG_LENGTH_BASE[symbol] +
						rg_bits(reader, RG_LENGTH_EXTRA[symbol]);
					int distance_symbol = rg_huffman_decode(reader, &distance);
					uint32_t back;
					uint32_t index;

					if (distance_symbol < 0 || distance_symbol >= 30) {
						return false;
					}
					back = RG_DISTANCE_BASE[distance_symbol] +
					       rg_bits(reader, RG_DISTANCE_EXTRA[distance_symbol]);
					if (reader->error || back > written ||
					    written + length > output_size) {
						return false;
					}
					for (index = 0; index < length; index++) {
						output[written] = output[written - back];
						written++;
					}
				}
			}
		} else {
			/* Dynamic Huffman (2) is out of scope and (3) is invalid. */
			return false;
		}

		if (last) {
			break;
		}
	}

	*out_written = written;
	return true;
}

/* --- decode --- */

static uint32_t rg_read_u32_be(const unsigned char *bytes)
{
	return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) | ((uint32_t)bytes[2] << 8) |
	       (uint32_t)bytes[3];
}

static uint8_t rg_paeth(uint8_t a, uint8_t b, uint8_t c)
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

static bool rg_png_unfilter(unsigned char *raw, uint32_t height, size_t row_bytes, uint32_t bpp)
{
	size_t stride = row_bytes + 1;
	uint32_t row;

	for (row = 0; row < height; row++) {
		unsigned char *line = raw + (size_t)row * stride + 1;
		const unsigned char *previous = row > 0 ? raw + (size_t)(row - 1) * stride + 1 : NULL;
		unsigned char filter = raw[(size_t)row * stride];
		size_t index;

		if (filter > 4) {
			return false;
		}

		for (index = 0; index < row_bytes; index++) {
			unsigned char left = index >= bpp ? line[index - bpp] : 0;
			unsigned char above = previous ? previous[index] : 0;
			unsigned char upper_left =
				(previous && index >= bpp) ? previous[index - bpp] : 0;

			switch (filter) {
			case 1:
				line[index] = (unsigned char)(line[index] + left);
				break;
			case 2:
				line[index] = (unsigned char)(line[index] + above);
				break;
			case 3:
				line[index] = (unsigned char)(line[index] +
							      ((int)left + (int)above) / 2);
				break;
			case 4:
				line[index] =
					(unsigned char)(line[index] +
							rg_paeth(left, above, upper_left));
				break;
			default:
				break;
			}
		}
	}

	return true;
}

bool rg_png_decode(const void *data, size_t size, rg_image *out_image)
{
	const unsigned char *bytes = (const unsigned char *)data;
	size_t offset = RG_PNG_SIGNATURE_SIZE;
	uint32_t width = 0;
	uint32_t height = 0;
	uint8_t color_type = 0;
	uint8_t bit_depth = 0;
	bool header_seen = false;
	bool end_seen = false;
	unsigned char *idat = NULL;
	size_t idat_size = 0;
	size_t idat_capacity = 0;
	size_t raw_size;
	unsigned char *raw = NULL;
	uint32_t channels;
	size_t row_bytes;
	size_t stride;
	uint32_t row;

	if (!out_image) {
		return false;
	}
	out_image->pixels = NULL;

	if (!data || size < RG_PNG_SIGNATURE_SIZE ||
	    memcmp(bytes, RG_PNG_SIGNATURE, RG_PNG_SIGNATURE_SIZE) != 0) {
		return false;
	}

	while (offset + 12 <= size) {
		uint32_t length = rg_read_u32_be(bytes + offset);
		const unsigned char *type = bytes + offset + 4;
		const unsigned char *chunk = bytes + offset + 8;
		uint32_t expected_crc;
		uint32_t actual_crc;
		size_t chunk_end;

		if (length > size || offset + 12 + length > size) {
			goto cleanup;
		}
		chunk_end = offset + 8 + length;

		expected_crc = rg_read_u32_be(bytes + chunk_end);
		actual_crc = rg_crc32(type, (size_t)length + 4, 0);
		if (expected_crc != actual_crc) {
			goto cleanup;
		}

		if (memcmp(type, "IHDR", 4) == 0) {
			if (length != RG_PNG_IHDR_SIZE) {
				goto cleanup;
			}
			width = rg_read_u32_be(chunk);
			height = rg_read_u32_be(chunk + 4);
			bit_depth = chunk[8];
			color_type = chunk[9];
			header_seen = true;
			if (width == 0 || height == 0 || bit_depth != 8 ||
			    (color_type != 2 && color_type != 6 && color_type != 0) ||
			    chunk[10] != 0 || chunk[11] != 0 || chunk[12] != 0) {
				goto cleanup;
			}
		} else if (memcmp(type, "IDAT", 4) == 0) {
			if (!header_seen) {
				goto cleanup;
			}
			if (idat_size + length > idat_capacity) {
				size_t capacity = idat_capacity ? idat_capacity : 4096;
				unsigned char *grown;

				while (capacity < idat_size + length) {
					capacity *= 2;
				}
				grown = rg_malloc(capacity);
				if (!grown) {
					goto cleanup;
				}
				if (idat) {
					memcpy(grown, idat, idat_size);
					rg_free(idat);
				}
				idat = grown;
				idat_capacity = capacity;
			}
			memcpy(idat + idat_size, chunk, length);
			idat_size += length;
		} else if (memcmp(type, "IEND", 4) == 0) {
			end_seen = true;
			break;
		}

		offset = chunk_end + 4;
	}

	if (!header_seen || !end_seen || idat_size == 0) {
		goto cleanup;
	}

	channels = color_type == 6 ? 4u : (color_type == 2 ? 3u : 1u);
	row_bytes = (size_t)width * channels;
	stride = row_bytes + 1;
	if ((size_t)height > SIZE_MAX / stride) {
		goto cleanup;
	}
	raw_size = (size_t)height * stride;

	raw = rg_malloc(raw_size);
	if (!raw) {
		goto cleanup;
	}

	{
		rg_bitreader reader;
		size_t written = 0;
		uint32_t declared;
		uint32_t computed;

		if (idat_size < 6) {
			goto cleanup;
		}
		if ((idat[0] & 0x0Fu) != 8 || (((uint32_t)idat[0] << 8) | idat[1]) % 31u != 0 ||
		    (idat[1] & 0x20u) != 0) {
			goto cleanup;
		}

		reader.data = idat + 2;
		reader.size = idat_size - 2;
		reader.bit = 0;
		reader.error = false;

		if (!rg_inflate_stream(&reader, raw, raw_size, &written) || written != raw_size) {
			goto cleanup;
		}

		reader.bit = (reader.bit + 7u) & ~(size_t)7u;
		if ((reader.bit >> 3) + 4 > reader.size) {
			goto cleanup;
		}
		declared = rg_read_u32_be(reader.data + (reader.bit >> 3));
		computed = rg_adler32(raw, raw_size);
		if (declared != computed) {
			goto cleanup;
		}
	}

	if (!rg_png_unfilter(raw, height, row_bytes, channels)) {
		goto cleanup;
	}

	out_image->width = width;
	out_image->height = height;
	out_image->channels = channels == 1 ? 3u : channels;
	out_image->pixels = rg_malloc((size_t)width * height * out_image->channels);
	if (!out_image->pixels) {
		goto cleanup;
	}

	for (row = 0; row < height; row++) {
		const unsigned char *source = raw + (size_t)row * stride + 1;
		unsigned char *target =
			out_image->pixels + (size_t)row * width * out_image->channels;

		if (channels == 1) {
			uint32_t column;

			for (column = 0; column < width; column++) {
				target[column * 3 + 0] = source[column];
				target[column * 3 + 1] = source[column];
				target[column * 3 + 2] = source[column];
			}
		} else {
			memcpy(target, source, row_bytes);
		}
	}

	rg_free(raw);
	rg_free(idat);
	return true;

cleanup:
	rg_free(raw);
	rg_free(idat);
	return false;
}

bool rg_png_read_file(const char *path, rg_image *out_image)
{
	wchar_t wide_path[512];
	HANDLE file;
	LARGE_INTEGER file_size;
	unsigned char *bytes = NULL;
	DWORD read = 0;
	bool ok = false;

	if (!out_image) {
		return false;
	}
	out_image->pixels = NULL;

	if (!rg_png_utf8_to_wide(path, wide_path, sizeof(wide_path) / sizeof(wide_path[0]))) {
		return false;
	}

	file = CreateFileW(wide_path, GENERIC_READ, FILE_SHARE_READ, NULL, OPEN_EXISTING,
			   FILE_ATTRIBUTE_NORMAL, NULL);
	if (file == INVALID_HANDLE_VALUE) {
		return false;
	}

	if (!GetFileSizeEx(file, &file_size) || file_size.QuadPart <= 0 ||
	    file_size.QuadPart > (LONGLONG)(SIZE_MAX / 2) ||
	    file_size.QuadPart > (LONGLONG)0x7fffffffu) {
		CloseHandle(file);
		return false;
	}

	bytes = rg_malloc((size_t)file_size.QuadPart);
	if (!bytes) {
		CloseHandle(file);
		return false;
	}

	ok = ReadFile(file, bytes, (DWORD)file_size.QuadPart, &read, NULL) != 0 &&
	     read == (DWORD)file_size.QuadPart;
	CloseHandle(file);

	if (ok) {
		ok = rg_png_decode(bytes, read, out_image);
	}

	rg_free(bytes);
	return ok;
}

void rg_image_free(rg_image *image)
{
	if (!image) {
		return;
	}
	rg_free(image->pixels);
	image->pixels = NULL;
	image->width = 0;
	image->height = 0;
	image->channels = 0;
}
