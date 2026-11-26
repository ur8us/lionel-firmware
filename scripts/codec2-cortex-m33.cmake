set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(MICROCONTROLLER_BUILD ON CACHE BOOL "Build Codec 2 without position independent code")
set(CODEC2_OPTIONS
  -mcpu=cortex-m33 -mthumb -mfloat-abi=hard -mfpu=fpv5-sp-d16
  -ffunction-sections -fdata-sections -DNDEBUG
  -D__EMBEDDED__ -DFREEDV_MODE_EN_DEFAULT=0
  -DFREEDV_MODE_1600_EN=1 -DFREEDV_MODE_700D_EN=1
  -DCODEC2_MODE_EN_DEFAULT=0 -DCODEC2_MODE_1300_EN=1 -DCODEC2_MODE_700C_EN=1
  -Dprintf=lionel_codec2_printf -Dfprintf=lionel_codec2_fprintf -Dputs=lionel_codec2_puts
  -Dfopen=lionel_codec2_fopen -Dfwrite=lionel_codec2_fwrite -Dexit=lionel_codec2_exit
  -Dmalloc=codec2_malloc -Dcalloc=codec2_calloc -Dfree=codec2_free
)
# The FT4/FT8 front end also links KISS FFT. Keep the two libraries' FFT ABIs
# and compile-time options independent.
foreach(symbol kiss_fft kiss_fft_alloc kiss_fft_cleanup kiss_fft_next_fast_size
               kiss_fftr kiss_fftr_alloc kiss_fftri kiss_fft_stride)
  list(APPEND CODEC2_OPTIONS "-D${symbol}=codec2_${symbol}")
endforeach()
list(JOIN CODEC2_OPTIONS " " CMAKE_C_FLAGS_INIT)
set(CMAKE_CXX_FLAGS_INIT "${CMAKE_C_FLAGS_INIT}")
