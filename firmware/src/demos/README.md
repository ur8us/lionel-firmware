# CW demo recording

`cw-20m.ima` is adapted from [KC2LRC (FN13wa) 20M CW Wideband I/Q Recording](https://doi.org/10.5281/zenodo.858422) by Sam Rose (KC2LRC), licensed [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). The off-air excerpt starts five seconds into `KC2LRC_20170821_163000_14091kHz.wav` (21 August 2017 at 16:30 UTC) and runs continuously for 140 seconds.

The 192 ksps I/Q was demodulated at a fixed 14.036500 MHz USB dial frequency. The 100–2,900 Hz audio passband uses a fixed gain throughout, with 20 ms fades at the two clip edges. FFmpeg encoded the mono 12 ksps waveform as IMA ADPCM with `-c:a adpcm_ima_wav -block_size 256`. The firmware asset is the WAV data chunk. Each block carries 505 samples, including its initial predictor. Lionel uses the first 1,680,000 samples.
