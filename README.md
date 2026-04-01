## GPS to GPMF

GPX to GPMF Converter with Enhanced GPS Metadata
 * Converts GPX files directly to GoPro GPMF format in MP4
 * Includes GPS fix quality and precision data for compatibility with tools like Rouvy Route Creator

# Prerequisite
Clone  [gpmf-write](https://github.com/gopro/gpmf-write) and add to the gpmf-write cloned directory.

# Compile
Compile (from gpmf-write directory):
```bash
gcc -o gpx_to_gpmf gpx_to_gpmf.c \
  GPMF_writer.c demo/GPMF_mp4writer.c demo/GPMF_parser.c \
  demo/GPMF_print.c -I. -Idemo -lm -D_FILE_OFFSET_BITS=64
```

# Usage
```bash
./gpx_to_gpmf input.gpx output.mp4
```
