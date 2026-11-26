/* Platform hooks for Codec 2's embedded API. Runtime status is sent by Rust. */
#include <stddef.h>
#include <stdio.h>

struct complex_sample {
    float re;
    float im;
};

void codec2_complex_dot_product_f32(const struct complex_sample *left,
                                    const struct complex_sample *right,
                                    size_t count, float *real, float *imag)
{
    float re = 0.0f, im = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        re += left[i].re * right[i].re - left[i].im * right[i].im;
        im += left[i].re * right[i].im + left[i].im * right[i].re;
    }
    *real = re;
    *imag = im;
}

int lionel_codec2_printf(const char *format, ...) { (void)format; return 0; }
int lionel_codec2_fprintf(FILE *file, const char *format, ...)
{
    (void)file;
    (void)format;
    return 0;
}
int lionel_codec2_puts(const char *message) { (void)message; return 0; }


FILE *lionel_codec2_fopen(const char *path, const char *mode)
{
    (void)path;
    (void)mode;
    return NULL;
}

size_t lionel_codec2_fwrite(const void *data, size_t bytes, size_t count, FILE *file)
{
    (void)data;
    (void)bytes;
    (void)count;
    (void)file;
    return 0;
}
