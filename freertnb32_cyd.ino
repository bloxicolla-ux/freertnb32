#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_ST7789.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <atomic>
#include <time.h>
#include <SD.h>
#include <Preferences.h>
#include <JPEGDEC.h>
// Both decoder headers define these private helper macros.
#undef INTELSHORT
#undef INTELLONG
#undef MOTOSHORT
#undef MOTOLONG
#include <PNGdec.h>

// Keep the launcher type visible to sketch prototype generation.
struct AppTile;
static void appIcon(const AppTile &app, int col, int y, int index);
// Nofrendo: nes.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes.h: NES console emulation header
**
*/


#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef int8_t int8;
typedef int16_t int16;
typedef int32_t int32;
typedef int64_t int64;
typedef uint8_t uint8;
typedef uint16_t uint16;
typedef uint32_t uint32;
typedef uint64_t uint64;

typedef struct nes_s nes_t;


// Nofrendo: config.h
#define APP_STRING  "Nofrendo"
#define APP_VERSION "3.0"

/* Uncomment to enable debugging messages */
// #define NOFRENDO_DEBUG

/* Uncomment to enable live dissassembler */
// #define NES6502_DISASM

/* Uncomment to save/load a game's SRAM to disk */
// #define USE_SRAM_FILE

/* Uncomment on big-endian machines */
// #define IS_BIG_ENDIAN



// Nofrendo: apu.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/apu.h: Sound emulation header
**
*/


#define  APU_WRA0       0x4000
#define  APU_WRA1       0x4001
#define  APU_WRA2       0x4002
#define  APU_WRA3       0x4003
#define  APU_WRB0       0x4004
#define  APU_WRB1       0x4005
#define  APU_WRB2       0x4006
#define  APU_WRB3       0x4007
#define  APU_WRC0       0x4008
#define  APU_WRC2       0x400A
#define  APU_WRC3       0x400B
#define  APU_WRD0       0x400C
#define  APU_WRD2       0x400E
#define  APU_WRD3       0x400F
#define  APU_WRE0       0x4010
#define  APU_WRE1       0x4011
#define  APU_WRE2       0x4012
#define  APU_WRE3       0x4013

#define  APU_SMASK      0x4015
#define  APU_FRAME_IRQ  0x4017

/* length of generated noise */
#define  APU_NOISE_32K  0x7FFF
#define  APU_NOISE_93   93


/* channel structures */
/* As much data as possible is precalculated,
** to keep the sample processing as lean as possible
*/

typedef struct
{
   uint8 regs[4];

   bool enabled;

   float accum;
   int freq;
   int output_vol;
   int fixed_envelope;
   int holdnote;
   int volume;

   int sweep_phase;
   int sweep_delay;
   int sweep_on;
   int sweep_shifts;
   int sweep_inc;

   /* this may not be necessary in the future */
   int freq_limit;
   int env_phase;
   int env_delay;
   int env_vol;

   int vbl_length;
   int adder;
   int duty_flip;
} rectangle_t;

typedef struct
{
   uint8 regs[3];

   bool enabled;

   float accum;
   int freq;
   int output_vol;

   int holdnote;
   int counter_started;
   /* quasi-hack */
   int write_latency;

   int vbl_length;
   int adder;
   int linear_length;
} triangle_t;


typedef struct
{
   uint8 regs[3];

   bool enabled;

   float accum;
   int freq;
   int output_vol;

   int env_phase;
   int env_delay;
   int env_vol;
   int fixed_envelope;
   int holdnote;

   uint8 volume;
   uint8 xor_tap;
   uint16 shift_reg;

   int vbl_length;
} noise_t;

typedef struct
{
   uint8 regs[4];

   /* bodge for timestamp queue */
   bool enabled;
   bool looping;
   bool irq_gen;
   bool irq_occurred;

   float accum;
   int freq;
   int output_vol;

   int address;
   int cached_addr;
   int dma_length;
   int cached_dmalength;
   int cur_byte;
} dmc_t;

enum
{
   APU_FILTER_NONE,
   APU_FILTER_LOWPASS,
   APU_FILTER_WEIGHTED
};

/* external sound chip stuff */
typedef struct
{
   void  (*reset)(void);
   int   (*process)(void);
} apuext_t;

typedef enum
{
   APU_FILTER_TYPE,
   APU_CHANNEL1_EN,
   APU_CHANNEL2_EN,
   APU_CHANNEL3_EN,
   APU_CHANNEL4_EN,
   APU_CHANNEL5_EN,
   APU_CHANNEL6_EN,
} apu_option_t;

typedef struct
{
   rectangle_t rectangle[2];
   triangle_t triangle;
   noise_t noise;
   dmc_t dmc;
   uint8 control_reg;

   int samples_per_frame;
   int sample_rate;
   bool stereo;

   short *buffer;

   int prev_sample;

   float cycle_rate;

   struct {
      unsigned state;
      unsigned step;
      unsigned cycles;
      bool irq_occurred;
      bool disable_irq;
   } fc;

   /* look up table madness */
   int decay_lut[16];
   int vbl_lut[32];
   int trilength_lut[128];

   /* external sound chip */
   const apuext_t *ext;

   /* Misc runtime options */
   int options[16];
} apu_t;

/* Function prototypes */
apu_t *apu_init(int sample_rate, bool stereo);
void apu_reset(void);
void apu_shutdown(void);
void apu_setext(const apuext_t *ext);

void apu_emulate(void);

void apu_setopt(apu_option_t n, int val);
int  apu_getopt(apu_option_t n);

void apu_setcontext(const apu_t *src);
void apu_getcontext(apu_t *dest);

void apu_process(short *buffer, size_t num_samples, bool stereo);
void apu_fc_advance(int cycles);

uint8 apu_read(uint32 address);
void apu_write(uint32 address, uint8 value);



// Nofrendo: cpu.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/cpu.h: CPU emulation header
**
*/


/* NOTE: 16-bit addresses avoided like the plague: use 32-bit values
**       wherever humanly possible
*/

/* P (flag) register bitmasks */
#define  N_FLAG         0x80
#define  V_FLAG         0x40
#define  R_FLAG         0x20  /* Reserved, always 1 */
#define  B_FLAG         0x10
#define  D_FLAG         0x08
#define  I_FLAG         0x04
#define  Z_FLAG         0x02
#define  C_FLAG         0x01

/* Vector addresses */
#define  NMI_VECTOR     0xFFFA
#define  RESET_VECTOR   0xFFFC
#define  IRQ_VECTOR     0xFFFE

/* cycle counts for interrupts */
#define  INT_CYCLES     7
#define  RESET_CYCLES   6

#define  NMI_MASK       0x01
#define  IRQ_MASK       0x02

typedef struct
{
   uint32 pc_reg;
   uint8 a_reg;
   uint8 x_reg, y_reg;
   uint8 s_reg, p_reg;

   uint8 *zp, *stack;
   uint8 **pages;

   bool int_pending;
   bool jammed;

   long total_cycles;
   long burn_cycles;
} nes6502_t;

/* Functions which govern the 6502's execution */
int nes6502_execute(int cycles);
void nes6502_nmi(void);
void nes6502_irq(void);
void nes6502_irq_clear(void);
uint32 nes6502_getcycles(void);
void nes6502_burn(int cycles);

nes6502_t *nes6502_init(uint8 **memmap);
void nes6502_reset(void);
void nes6502_shutdown(void);

void nes6502_setcontext(const nes6502_t *src);
void nes6502_getcontext(nes6502_t *dest);



// Nofrendo: ppu.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/ppu.h: Graphics emulation header
**
*/


/* PPU Memory defines */
#define PPU_ADDRSPACE 0x4000
#define PPU_PAGESIZE  0x400
#define PPU_PAGEMASK  0x3FF
#define PPU_PAGESHIFT (10)
#define PPU_PAGECOUNT (PPU_ADDRSPACE / PPU_PAGESIZE)

/* PPU register defines */
#define  PPU_CTRL0            0x2000
#define  PPU_CTRL1            0x2001
#define  PPU_STAT             0x2002
#define  PPU_OAMADDR          0x2003
#define  PPU_OAMDATA          0x2004
#define  PPU_SCROLL           0x2005
#define  PPU_VADDR            0x2006
#define  PPU_VDATA            0x2007

#define  PPU_OAMDMA           0x4014

/* $2000 */
#define  PPU_CTRL0F_NMI       0x80
#define  PPU_CTRL0F_OBJ16     0x20
#define  PPU_CTRL0F_BGADDR    0x10
#define  PPU_CTRL0F_OBJADDR   0x08
#define  PPU_CTRL0F_ADDRINC   0x04
#define  PPU_CTRL0F_NAMETAB   0x03

/* $2001 */
#define  PPU_CTRL1F_OBJON     0x10
#define  PPU_CTRL1F_BGON      0x08
#define  PPU_CTRL1F_OBJMASK   0x04
#define  PPU_CTRL1F_BGMASK    0x02

/* $2002 */
#define  PPU_STATF_VBLANK     0x80
#define  PPU_STATF_STRIKE     0x40
#define  PPU_STATF_MAXSPRITE  0x20

/* Sprite attribute byte bitmasks */
#define  OAMF_VFLIP           0x80
#define  OAMF_HFLIP           0x40
#define  OAMF_BEHIND          0x20

/* Maximum number of sprites per horizontal scanline */
#define  PPU_MAXSPRITE        8

/* Some mappers need to hook into the PPU's internals */
typedef void (*ppu_latchfunc_t)(uint32 address, uint8 value);
typedef uint8 (*ppu_vreadfunc_t)(uint32 address, uint8 value);

enum
{
   // Start at 192 because it's unlikely that a pixel will have both BG_TRANS|SP_PIXEL
   PPU_GUI_BLACK = 192,
   PPU_GUI_DKGRAY,
   PPU_GUI_GRAY,
   PPU_GUI_LTGRAY,
   PPU_GUI_WHITE,
   PPU_GUI_RED,
   PPU_GUI_GREEN,
   PPU_GUI_BLUE,
};

typedef enum
{
   PPU_DRAW_SPRITES,
   PPU_DRAW_BACKGROUND,
   PPU_LIMIT_SPRITES,
   PPU_OPTIONS_COUNT,
} ppu_option_t;

typedef enum
{
   PPU_MIRROR_SCR0 = 0,
   PPU_MIRROR_SCR1 = 1,
   PPU_MIRROR_HORI = 2,
   PPU_MIRROR_VERT = 3,
   PPU_MIRROR_FOUR = 4,
} ppu_mirror_t;

typedef struct
{
   uint8 y_loc;
   uint8 tile;
   uint8 attr;
   uint8 x_loc;
} ppu_obj_t;

typedef struct
{
   /* The NES has only 2 nametables, but we allocate 4 for mappers to use */
   uint8 *nametab; // [PPU_PAGESIZE * 4];

   /* Sprite memory */
   uint8 oam[256];

   /* Internal palette */
   uint8 palette[32];

   /* VRAM (CHR RAM/ROM) paging */
   uint8 *page[PPU_PAGECOUNT];

   /* Hardware registers */
   uint8 ctrl0, ctrl1, stat, oam_addr, nametab_base;
   uint8 latch, vdata_latch, tile_xofs, flipflop;
   int   vaddr, vaddr_latch, vaddr_inc;
   uint8 nt_map[4];

   int  obj_height, obj_base, bg_base;
   bool left_bg_on, left_obj_on;
   bool bg_on, obj_on;

   bool strikeflag;
   uint32 strike_cycle;

   int scanlines;
   int scanline;

   /* Determines if left column can be cropped/blanked */
   int left_bg_counter;

   /* Callbacks for naughty mappers */
   ppu_latchfunc_t latchfunc; // For MMC2 and MMC4
   ppu_vreadfunc_t vreadfunc; // For MMC5

   bool vram_accessible;
   bool vram_present;

   /* Misc runtime options */
   int options[16];
} ppu_t;

/* Mirroring / Paging */
void ppu_setpage(uint32 page_num, uint8 *location);
void ppu_setnametable(uint8 index, uint8 table);
void ppu_setmirroring(ppu_mirror_t type);
uint8 *ppu_getpage(uint32 page_num);
uint8 *ppu_getnametable(uint8 table);

/* Control */
ppu_t *ppu_init(void);
void ppu_reset(void);
void ppu_shutdown(void);
bool ppu_enabled(void);
void ppu_setopt(ppu_option_t n, int val);
int ppu_getopt(ppu_option_t n);

void ppu_setlatchfunc(ppu_latchfunc_t func);
void ppu_setvreadfunc(ppu_vreadfunc_t func);

void ppu_setcontext(const ppu_t *src);
void ppu_getcontext(ppu_t *dst);

/* IO */
uint8 ppu_read(uint32 address);
void ppu_write(uint32 address, uint8 value);

/* Rendering */
void ppu_renderline(uint8 *bmp, int scanline, bool draw_flag);
void ppu_endline(void);

/* Debugging */
void ppu_dumppattern(uint8 *bmp, int table_num, int x_loc, int y_loc, int col);
void ppu_dumpoam(uint8 *bmp, int x_loc, int y_loc);



// Nofrendo: mmc.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/mmc.h: Mapper emulation header
**
*/


typedef struct mapper_s mapper_t;
typedef const mapper_t mapintf_t;



// Nofrendo: state.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/state.h: Save state support header
**
*/


int state_load(const char *fn);
int state_save(const char *fn);




// Nofrendo: rom.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/rom.h: ROM loader header
**
*/


#define ROM_NES_MAGIC          "NES\x1A"
#define ROM_NSF_MAGIC          "NESM\x1A"
#define ROM_FDS_MAGIC          "FDS\x1A"
#define ROM_FDS_RAW_MAGIC      "\x01*NINTENDO-HVC*"

#define ROM_FLAG_FOURSCREEN     0x08
#define ROM_FLAG_TRAINER        0x04
#define ROM_FLAG_BATTERY        0x02
#define ROM_FLAG_VERTICAL       0x01

#define ROM_PRG_BANK_SIZE       0x2000
#define ROM_CHR_BANK_SIZE       0x2000

typedef enum
{
   ROM_TYPE_INVALID = 0,
   ROM_TYPE_INES,
   ROM_TYPE_FDS,
   ROM_TYPE_NSF,
} rom_type_t;

typedef struct __attribute__((packed))
{
   uint8 magic[4];
   uint8 prg_banks;
   uint8 chr_banks;
   uint8 rom_type;
   uint8 mapper_hinybble;
   uint32 reserved1;
   uint32 reserved2;
} inesheader_t;

typedef struct __attribute__((packed))
{
   uint8 magic[4];
   uint8 sides;
   uint8 reserved[11];
} fdsheader_t;

typedef struct __attribute__((packed))
{
   uint8 magic[5];
   uint8 version;
   uint8 total_songs;
   uint8 first_song;
   uint16 load_addr;
   uint16 init_addr;
   uint16 play_addr;
   char name[32];
   char artist[32];
   char copyright[32];
   uint16 ntsc_speed;
   uint8 banks[8];
   uint16 pal_speed;
   uint8 region;
   uint8 expansion;
} nsfheader_t;

typedef struct
{
   rom_type_t type;
   uint8 mapper_number;
   uint8 mirroring;
   uint8 system;
   uint32 checksum;

   uint8 *data_ptr;
   size_t data_len;

   uint8 *prg_rom;
   uint8 *chr_rom;
   uint8 *prg_ram;
   uint8 *chr_ram;
   uint8 *trainer;

   bool free_data_ptr;
   bool free_prg_rom;
   bool free_chr_rom;
   bool free_trainer;

   bool battery;
   bool disksystem;
   bool fourscreen;
   bool vertical;

   int prg_rom_banks;
   int chr_rom_banks;
   int prg_ram_banks;
   int chr_ram_banks;

   char *filename;
} rom_t;


rom_t *rom_loadfile(const char *filename);
rom_t *rom_loadmem(uint8 *data, size_t size);
void rom_free(void);

void rom_savesram(const char *filename);
void rom_loadsram(const char *filename);



// Nofrendo: mem.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/mem.h: Memory emulation header
**
*/


#define MEM_ADDRSPACE 0x10000
#define MEM_PAGESIZE  0x800
#define MEM_PAGEMASK  0x7FF
#define MEM_PAGESHIFT (11)
#define MEM_PAGECOUNT (MEM_ADDRSPACE / MEM_PAGESIZE)

#define MEM_RAMSIZE   0x800

#define MEM_PAGE_HAS_READ_HANDLER   (1 << 0)
#define MEM_PAGE_HAS_WRITE_HANDLER  (1 << 2)
#define MEM_PAGE_HAS_MEMORY         (1 << 3)

#define MEM_PAGE_NOT_MAPPED         NULL

#define MEM_HANDLERS_MAX     32

#define LAST_MEMORY_HANDLER  { (uint32)-1, (uint32)-1, NULL }

typedef struct
{
   uint32 min_range, max_range;
   uint8 (*handler)(uint32 address);
} mem_read_handler_t;

typedef struct
{
   uint32 min_range, max_range;
   void (*handler)(uint32 address, uint8 value);
} mem_write_handler_t;

typedef struct
{
   // System RAM
   uint8 ram[MEM_RAMSIZE];

   /* Memory map */
   uint8 *pages[MEM_PAGECOUNT];
   uint32 flags[MEM_PAGECOUNT];

   /* Special memory handlers */
   mem_read_handler_t read_handlers[MEM_HANDLERS_MAX];
   mem_write_handler_t write_handlers[MEM_HANDLERS_MAX];

   /* Dummy memory to trap access to unmapped regions */
   uint8 *dummy; // [MEM_PAGESIZE]
} mem_t;

mem_t *mem_init_(void);
void mem_shutdown(void);
void mem_reset(void);
void mem_setpage(uint32 page, uint8 *ptr);
uint8 *mem_getpage(uint32 page);
uint8 mem_getbyte(uint32 address);
uint32 mem_getword(uint32 address);
void mem_putbyte(uint32 address, uint8 value);



#define PRG_RAM ((uint8*)1)
#define PRG_ROM ((uint8*)2)
#define PRG_ANY ((uint8*)3)
#define CHR_RAM ((uint8*)4)
#define CHR_ROM ((uint8*)5)
#define CHR_ANY ((uint8*)6)

struct mapper_s
{
   int number;                         /* mapper number */
   const char *name;                   /* mapper name */
   void (*init)(rom_t *cart);          /* init routine */
   void (*vblank)(nes_t *nes);         /* vblank callback */
   void (*hblank)(nes_t *nes);         /* hblank callback */
   void (*get_state)(uint8 *state);    /* get state (uint8 *(state[512])) */
   void (*set_state)(uint8 *state);    /* set state (uint8 *(state[512])) */
   mem_read_handler_t mem_read[4];     /* memory read structure */
   mem_write_handler_t mem_write[4];   /* memory write structure */
   // apuext_t *sound_ext;                /* external sound device */
   // ppu_latchfunc_t ppu_latch;
   // ppu_vreadfunc_t ppu_vread;
};

#define MMC_LASTBANK      -1

#define mmc_bankvrom(a, b, c) mmc_bankchr(a, b, c, CHR_ANY)
#define mmc_bankrom(a, b, c) mmc_bankprg(a, b, c, PRG_ROM)

mapper_t *mmc_init(rom_t *cart);
void mmc_shutdown(void);
void mmc_reset(void);
void mmc_bankprg(unsigned size, unsigned address, int bank, uint8 *base);
void mmc_bankchr(unsigned size, unsigned address, int bank, uint8 *base);





// Nofrendo: input.h
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/input.h: Input emulation header
**
*/


/* NES control pad bitmasks */
#define NES_PAD_A 0x01
#define NES_PAD_B 0x02
#define NES_PAD_SELECT 0x04
#define NES_PAD_START 0x08
#define NES_PAD_UP 0x10
#define NES_PAD_DOWN 0x20
#define NES_PAD_LEFT 0x40
#define NES_PAD_RIGHT 0x80

#define NES_ZAPPER_HIT 0x01
#define NES_ZAPPER_MISS 0x02
#define NES_ZAPPER_TRIG 0x04

typedef enum
{
    NES_NOTHING,
    NES_JOYPAD,
    NES_ZAPPER,
} nes_dev_t;

typedef struct
{
    nes_dev_t type;
    uint8 state;
    uint8 reads;
} input_t;

input_t *input_init(void);
void input_reset(void);
void input_connect(int port, nes_dev_t type);
void input_update(int port, int state);
uint8 input_read(uint32 address);
void input_write(uint32 address, uint8 value);



// Nofrendo: utils.h

#ifdef RETRO_GO
#include <rg_system.h>
#define LOG_PRINTF(level, x...) rg_system_log(RG_LOG_PRINTF, NULL, x)
#define CRC32(a, b, c) rg_crc32(a, b, c)
#else
#include <stdio.h>
#define LOG_PRINTF(level, x...) printf(x)
#define CRC32(a, b, c) (0)
#endif

#define MESSAGE_ERROR(x...) LOG_PRINTF(1, "!! " x)
#define MESSAGE_WARN(x...)  LOG_PRINTF(2, " ! " x)
#define MESSAGE_INFO(x...)  LOG_PRINTF(3, x)
#ifdef NOFRENDO_DEBUG
#define MESSAGE_DEBUG(x, ...) LOG_PRINTF(4, "> %s: " x, __func__, ## __VA_ARGS__)
#else
#define MESSAGE_DEBUG(x...)
#endif
#define MESSAGE_TRACE(x, ...) LOG_PRINTF(4, "~ %s: " x, __func__, ## __VA_ARGS__)

#undef MIN
#define MIN(a, b) ({__typeof__(a) _a = (a); __typeof__(b) _b = (b);_a < _b ? _a : _b; })
#undef MAX
#define MAX(a, b) ({__typeof__(a) _a = (a); __typeof__(b) _b = (b);_a > _b ? _a : _b; })

#define ASSERT(expr) while (!(expr)) { LOG_PRINTF(1, "ASSERTION FAILED IN %s: " #expr "\n", __func__); abort(); }
#define UNUSED(x) (void)x



#define NES_SCREEN_WIDTH      (256)
#define NES_SCREEN_HEIGHT     (240)
#define NES_SCREEN_OVERDRAW   (8)
#define NES_SCREEN_PITCH      (8 + 256 + 8)

#define NES_SCREEN_GETPTR(buf, x, y)     ((buf) + ((y) * NES_SCREEN_PITCH) + (x) + NES_SCREEN_OVERDRAW)

#define NES_CPU_CLOCK_NTSC      (1789773)
#define NES_CPU_CLOCK_PAL       (1662607)
#define NES_REFRESH_RATE_NTSC   (60)
#define NES_REFRESH_RATE_PAL    (50)
#define NES_SCANLINES_NTSC      (262)
#define NES_SCANLINES_PAL       (312)

typedef enum
{
    SYS_NES_NTSC,
    SYS_NES_PAL,
    SYS_FAMICOM,
    SYS_UNKNOWN,
    SYS_DETECT = -1,
} nes_type_t;

typedef void (nes_timer_t)(int cycles);

typedef struct nes_s
{
    /* Hardware */
    nes6502_t *cpu;
    ppu_t *ppu;
    apu_t *apu;
    mem_t *mem;
    rom_t *cart;
    mapper_t *mapper;
    input_t *input;

    /* Video buffer */
    uint8 *vidbuf; // [NES_SCREEN_PITCH * NES_SCREEN_HEIGHT]

    /* Misc */
    nes_type_t system;
    int overscan;
    char *fds_bios;

    /* Timing constants */
    int refresh_rate;
    int scanlines_per_frame;
    int cycles_per_scanline;
    int cpu_clock;

    /* Timing counters */
    int scanline;
    int cycles;

    /* Periodic timer */
    nes_timer_t *timer_func;
    int timer_period;

    /* Port functions */
    void (*blit_func)(uint8 *);
} nes_t;

nes_t *nes_getptr(void);
nes_t *nes_init(nes_type_t system, int sample_rate, bool stereo, const char *fds_bios);
uint8 *nes_setvidbuf(uint8 *vidbuf);
void nes_shutdown(void);
int nes_insertcart(rom_t *cart);
int nes_loadfile(const char *filename);
void nes_settimer(nes_timer_t *func, int period);
void nes_emulate(bool draw);
void nes_reset(bool hard_reset);


// Nofrendo: palettes.h
#include <stdint.h>

static const uint8_t gui_pal[8 * 3] =
{
    0x00, 0x00, 0x00, /* black      */
    0x3F, 0x3F, 0x3F, /* dark gray  */
    0x7F, 0x7F, 0x7F, /* gray       */
    0xBF, 0xBF, 0xBF, /* light gray */
    0xFF, 0xFF, 0xFF, /* white      */
    0xFF, 0x00, 0x00, /* red        */
    0x00, 0xFF, 0x00, /* green      */
    0x00, 0x00, 0xFF, /* blue       */
};

static const uint8_t nes_palettes[][192] = {
    {  // NES_PALETTE_NOFRENDO
        0x80, 0x80, 0x80, 0x10, 0x57, 0x9F, 0x43, 0x3A, 0xB0, 0x77, 0x22, 0xA6, 0x9F, 0x14, 0x83, 0xB0, 0x14, 0x51, 0xA6, 0x23, 0x1D, 0x83, 0x3D, 0x00,
        0x51, 0x59, 0x00, 0x1D, 0x72, 0x00, 0x00, 0x80, 0x10, 0x00, 0x7F, 0x43, 0x00, 0x70, 0x77, 0x00, 0x00, 0x00, 0x05, 0x05, 0x05, 0x05, 0x05, 0x05,
        0xC0, 0xC0, 0xC0, 0x39, 0x80, 0xC8, 0x6C, 0x63, 0xD9, 0xA0, 0x4A, 0xCF, 0xC8, 0x3D, 0xAC, 0xD9, 0x3D, 0x7A, 0xCF, 0x4C, 0x46, 0xAC, 0x66, 0x1E,
        0x7A, 0x82, 0x0D, 0x46, 0x9B, 0x17, 0x1E, 0xA9, 0x39, 0x0D, 0xA8, 0x6C, 0x17, 0x99, 0xA0, 0x3D, 0x3D, 0x3D, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A, 0x0A,
        0xFF, 0xFF, 0xFF, 0x81, 0xC8, 0xFF, 0xB3, 0xAB, 0xFF, 0xE7, 0x92, 0xFF, 0xFF, 0x84, 0xF4, 0xFF, 0x85, 0xC2, 0xFF, 0x94, 0x8D, 0xF4, 0xAD, 0x65,
        0xC2, 0xCA, 0x54, 0x8D, 0xE3, 0x5E, 0x65, 0xF0, 0x81, 0x54, 0xF0, 0xB3, 0x5E, 0xE1, 0xE7, 0x78, 0x78, 0x78, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C,
        0xFF, 0xFF, 0xFF, 0xAD, 0xF3, 0xFF, 0xDF, 0xD6, 0xFF, 0xFF, 0xBE, 0xFF, 0xFF, 0xB0, 0xFF, 0xFF, 0xB1, 0xED, 0xFF, 0xBF, 0xB9, 0xFF, 0xD9, 0x91,
        0xED, 0xF6, 0x80, 0xB9, 0xFF, 0x8A, 0x91, 0xFF, 0xAD, 0x80, 0xFF, 0xDF, 0x8A, 0xFF, 0xFF, 0xC5, 0xC5, 0xC5, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    },

    // FirebrandX palettes:

    { // NES_PALETTE_COMPOSITE
        0x65, 0x65, 0x65, 0x00, 0x12, 0x7D, 0x18, 0x00, 0x8E, 0x36, 0x00, 0x82, 0x56, 0x00, 0x5D, 0x5A, 0x00, 0x18, 0x4F, 0x05, 0x00, 0x38, 0x19, 0x00,
        0x1D, 0x31, 0x00, 0x00, 0x3D, 0x00, 0x00, 0x41, 0x00, 0x00, 0x3B, 0x17, 0x00, 0x2E, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xAF, 0xAF, 0xAF, 0x19, 0x4E, 0xC8, 0x47, 0x2F, 0xE3, 0x6B, 0x1F, 0xD7, 0x93, 0x1B, 0xAE, 0x9E, 0x1A, 0x5E, 0x99, 0x32, 0x00, 0x7B, 0x4B, 0x00,
        0x5B, 0x67, 0x00, 0x26, 0x7A, 0x00, 0x00, 0x82, 0x00, 0x00, 0x7A, 0x3E, 0x00, 0x6E, 0x8A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0x64, 0xA9, 0xFF, 0x8E, 0x89, 0xFF, 0xB6, 0x76, 0xFF, 0xE0, 0x6F, 0xFF, 0xEF, 0x6C, 0xC4, 0xF0, 0x80, 0x6A, 0xD8, 0x98, 0x2C,
        0xB9, 0xB4, 0x0A, 0x83, 0xCB, 0x0C, 0x5B, 0xD6, 0x3F, 0x4A, 0xD1, 0x7E, 0x4D, 0xC7, 0xCB, 0x4C, 0x4C, 0x4C, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xC7, 0xE5, 0xFF, 0xD9, 0xD9, 0xFF, 0xE9, 0xD1, 0xFF, 0xF9, 0xCE, 0xFF, 0xFF, 0xCC, 0xF1, 0xFF, 0xD4, 0xCB, 0xF8, 0xDF, 0xB1,
        0xED, 0xEA, 0xA4, 0xD6, 0xF4, 0xA4, 0xC5, 0xF8, 0xB8, 0xBE, 0xF6, 0xD3, 0xBF, 0xF1, 0xF1, 0xB9, 0xB9, 0xB9, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    { // NES_PALETTE_NESCLASSIC
        0x61, 0x61, 0x61, 0x00, 0x00, 0x88, 0x1F, 0x0D, 0x99, 0x37, 0x13, 0x79, 0x56, 0x12, 0x60, 0x5D, 0x00, 0x10, 0x52, 0x0E, 0x00, 0x3A, 0x23, 0x08,
        0x21, 0x35, 0x0C, 0x0D, 0x41, 0x0E, 0x17, 0x44, 0x17, 0x00, 0x3A, 0x1F, 0x00, 0x2F, 0x57, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xAA, 0xAA, 0xAA, 0x0D, 0x4D, 0xC4, 0x4B, 0x24, 0xDE, 0x69, 0x12, 0xCF, 0x90, 0x14, 0xAD, 0x9D, 0x1C, 0x48, 0x92, 0x34, 0x04, 0x73, 0x50, 0x05,
        0x5D, 0x69, 0x13, 0x16, 0x7A, 0x11, 0x13, 0x80, 0x08, 0x12, 0x76, 0x49, 0x1C, 0x66, 0x91, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFC, 0xFC, 0xFC, 0x63, 0x9A, 0xFC, 0x8A, 0x7E, 0xFC, 0xB0, 0x6A, 0xFC, 0xDD, 0x6D, 0xF2, 0xE7, 0x71, 0xAB, 0xE3, 0x86, 0x58, 0xCC, 0x9E, 0x22,
        0xA8, 0xB1, 0x00, 0x72, 0xC1, 0x00, 0x5A, 0xCD, 0x4E, 0x34, 0xC2, 0x8E, 0x4F, 0xBE, 0xCE, 0x42, 0x42, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFC, 0xFC, 0xFC, 0xBE, 0xD4, 0xFC, 0xCA, 0xCA, 0xFC, 0xD9, 0xC4, 0xFC, 0xEC, 0xC1, 0xFC, 0xFA, 0xC3, 0xE7, 0xF7, 0xCE, 0xC3, 0xE2, 0xCD, 0xA7,
        0xDA, 0xDB, 0x9C, 0xC8, 0xE3, 0x9E, 0xBF, 0xE5, 0xB8, 0xB2, 0xEB, 0xC8, 0xB7, 0xE5, 0xEB, 0xAC, 0xAC, 0xAC, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    { // NES_PALETTE_NTSC
        0x6A, 0x6D, 0x6A, 0x00, 0x13, 0x80, 0x1E, 0x00, 0x8A, 0x39, 0x00, 0x7A, 0x55, 0x00, 0x56, 0x5A, 0x00, 0x18, 0x4F, 0x10, 0x00, 0x38, 0x21, 0x00,
        0x21, 0x33, 0x00, 0x00, 0x3D, 0x00, 0x00, 0x40, 0x00, 0x00, 0x39, 0x24, 0x00, 0x2E, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xB9, 0xBC, 0xB9, 0x18, 0x50, 0xC7, 0x4B, 0x30, 0xE3, 0x73, 0x22, 0xD6, 0x95, 0x1F, 0xA9, 0x9D, 0x28, 0x5C, 0x96, 0x3C, 0x00, 0x7A, 0x51, 0x00,
        0x5B, 0x67, 0x00, 0x22, 0x77, 0x00, 0x02, 0x7E, 0x02, 0x00, 0x76, 0x45, 0x00, 0x6E, 0x8A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0x68, 0xA6, 0xFF, 0x99, 0x92, 0xFF, 0xB0, 0x85, 0xFF, 0xD9, 0x75, 0xFD, 0xE3, 0x77, 0xB9, 0xE5, 0x8D, 0x68, 0xCF, 0xA2, 0x2C,
        0xB3, 0xAF, 0x0C, 0x7B, 0xC2, 0x11, 0x55, 0xCA, 0x47, 0x46, 0xCB, 0x81, 0x47, 0xC1, 0xC5, 0x4A, 0x4D, 0x4A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xCC, 0xEA, 0xFF, 0xDE, 0xDE, 0xFF, 0xEC, 0xDA, 0xFF, 0xF8, 0xD7, 0xFE, 0xFC, 0xD6, 0xF5, 0xFD, 0xDB, 0xCF, 0xF9, 0xE7, 0xB5,
        0xF1, 0xF0, 0xAA, 0xDA, 0xFA, 0xA9, 0xC9, 0xFF, 0xBC, 0xC3, 0xFB, 0xD7, 0xC4, 0xF6, 0xF6, 0xBE, 0xC1, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    { // NES_PALETTE_PVM
        0x69, 0x6E, 0x69, 0x00, 0x17, 0x74, 0x1E, 0x00, 0x87, 0x34, 0x00, 0x73, 0x56, 0x00, 0x57, 0x5E, 0x00, 0x13, 0x53, 0x1A, 0x00, 0x3B, 0x24, 0x00,
        0x24, 0x30, 0x00, 0x06, 0x3A, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x3B, 0x1E, 0x00, 0x30, 0x50, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xB9, 0xBE, 0xB9, 0x14, 0x53, 0xB9, 0x4D, 0x2C, 0xDA, 0x67, 0x1E, 0xDE, 0x98, 0x18, 0x9C, 0x9D, 0x23, 0x44, 0xA0, 0x3E, 0x00, 0x8D, 0x55, 0x00,
        0x65, 0x6D, 0x00, 0x2C, 0x79, 0x00, 0x00, 0x81, 0x00, 0x00, 0x7D, 0x42, 0x00, 0x78, 0x8A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0x69, 0xA8, 0xFF, 0x96, 0x91, 0xFF, 0xB2, 0x8A, 0xFA, 0xEA, 0x7D, 0xFA, 0xF3, 0x7B, 0xC7, 0xF1, 0x8F, 0x6C, 0xE6, 0xAD, 0x27,
        0xD7, 0xC8, 0x05, 0x90, 0xDF, 0x07, 0x64, 0xE5, 0x3C, 0x45, 0xE2, 0x7D, 0x48, 0xD5, 0xD9, 0x4B, 0x50, 0x4B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xD2, 0xEA, 0xFF, 0xE2, 0xE2, 0xFF, 0xE9, 0xD8, 0xFF, 0xF5, 0xD2, 0xFF, 0xF8, 0xD9, 0xEA, 0xFA, 0xDE, 0xB9, 0xF9, 0xE8, 0x9B,
        0xF3, 0xF2, 0x8C, 0xD3, 0xFA, 0x91, 0xB8, 0xFC, 0xA8, 0xAE, 0xFA, 0xCA, 0xCA, 0xF3, 0xF3, 0xBE, 0xC3, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
    { // NES_PALETTE_SMOOTH
        0x6A, 0x6D, 0x6A, 0x00, 0x13, 0x80, 0x1E, 0x00, 0x8A, 0x39, 0x00, 0x7A, 0x55, 0x00, 0x56, 0x5A, 0x00, 0x18, 0x4F, 0x10, 0x00, 0x3D, 0x1C, 0x00,
        0x25, 0x32, 0x00, 0x00, 0x3D, 0x00, 0x00, 0x40, 0x00, 0x00, 0x39, 0x24, 0x00, 0x2E, 0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xB9, 0xBC, 0xB9, 0x18, 0x50, 0xC7, 0x4B, 0x30, 0xE3, 0x73, 0x22, 0xD6, 0x95, 0x1F, 0xA9, 0x9D, 0x28, 0x5C, 0x98, 0x37, 0x00, 0x7F, 0x4C, 0x00,
        0x5E, 0x64, 0x00, 0x22, 0x77, 0x00, 0x02, 0x7E, 0x02, 0x00, 0x76, 0x45, 0x00, 0x6E, 0x8A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0x68, 0xA6, 0xFF, 0x8C, 0x9C, 0xFF, 0xB5, 0x86, 0xFF, 0xD9, 0x75, 0xFD, 0xE3, 0x77, 0xB9, 0xE5, 0x8D, 0x68, 0xD4, 0x9D, 0x29,
        0xB3, 0xAF, 0x0C, 0x7B, 0xC2, 0x11, 0x55, 0xCA, 0x47, 0x46, 0xCB, 0x81, 0x47, 0xC1, 0xC5, 0x4A, 0x4D, 0x4A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0xFF, 0xFF, 0xFF, 0xCC, 0xEA, 0xFF, 0xDD, 0xDE, 0xFF, 0xEC, 0xDA, 0xFF, 0xF8, 0xD7, 0xFE, 0xFC, 0xD6, 0xF5, 0xFD, 0xDB, 0xCF, 0xF9, 0xE7, 0xB5,
        0xF1, 0xF0, 0xAA, 0xDA, 0xFA, 0xA9, 0xC9, 0xFF, 0xBC, 0xC3, 0xFB, 0xD7, 0xC4, 0xF6, 0xF6, 0xBE, 0xC1, 0xBE, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    },
};


// Nofrendo: map000.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** map000.c: mapper 0 interface
**
*/




mapintf_t map0_intf =
{
    .number     = 0,
    .name       = "None",
    .init       = NULL,
    .vblank     = NULL,
    .hblank     = NULL,
    .get_state  = NULL,
    .set_state  = NULL,
    .mem_read   = {},
    .mem_write  = {},
};


// Nofrendo: map001.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** map001.c: MMC1 mapper interface
** Implemented by ducalex
**
*/



static uint8 regs[4];
static uint8 latch = 0;
static int bitcount = 0;
static int prg_banks = 0;


static void update_mirror()
{
    switch (regs[0] & 3)
    {
        case 0: ppu_setmirroring(PPU_MIRROR_SCR0); break;
        case 1: ppu_setmirroring(PPU_MIRROR_SCR1); break;
        case 2: ppu_setmirroring(PPU_MIRROR_VERT); break;
        case 3: ppu_setmirroring(PPU_MIRROR_HORI); break;
    }
}

static void update_chr()
{
    if (regs[0] & 0x10)
    {
        mmc_bankvrom(4, 0x0000, regs[1]);
        mmc_bankvrom(4, 0x1000, regs[2]);
    }
    else
    {
        mmc_bankvrom(8, 0x0000, regs[1] >> 1);
    }
}

static void update_prg()
{
    int offset = prg_banks >= 0x10 ? (regs[1] & 0x10) : 0;
    int bank = regs[3] & 0xF;
    int mode = (regs[0] >> 2) & 3;

    // Note: "fixed" banks do respect the offset!

    switch (mode)
    {
    case 0:
    case 1:
        // switch 32 KB at $8000, ignoring low bit of bank number
        mmc_bankrom(32, 0x8000, offset + (bank >> 1));
        break;

    case 2:
        // fix first bank at $8000 and switch 16 KB bank at $C000
        mmc_bankrom(16, 0x8000, offset);
        mmc_bankrom(16, 0xC000, offset + bank);
        break;

    case 3:
        // fix last bank at $C000 and switch 16 KB bank at $8000
        mmc_bankrom(16, 0x8000, offset + bank);
        mmc_bankrom(16, 0xC000, offset + ((prg_banks - 1) & 0xF));
        break;
    }
}

static void map001_write(uint32 address, uint8 value)
{
    // MESSAGE_INFO("MMC1 write: $%02X to $%04X\n", value, address);

    // Reset
    if (value & 0x80)
    {
        regs[0] |= 0x0C;
        bitcount = 0;
        latch = 0;
        update_prg();
        return;
    }

    // Serial data in
    latch |= ((value & 1) << bitcount++);

    /* Wait until we received 5 bits */
    if (bitcount != 5)
        return;

    // Only matters on fifth write
    int regnum = (address >> 13) & 0x3;

    regs[regnum] = latch;
    bitcount = 0;
    latch = 0;

    switch (regnum)
    {
    case 0:
        // Register 0: Control
        update_mirror();
        update_prg();
        update_chr();
        break;

    case 1:
        // Register 1: CHR bank 0
        update_chr();
        update_prg();
        break;

    case 2:
        // Register 2: CHR bank 1
        update_chr();
        break;

    case 3:
        // Register 3: PRG bank
        update_prg();
        break;
    }
}

static void map001_getstate(uint8 *state)
{
    state[0] = regs[0];
    state[1] = regs[1];
    state[2] = regs[2];
    state[3] = regs[3];
    state[4] = bitcount;
    state[5] = latch;
}

static void map001_setstate(uint8 *state)
{
    regs[0]  = state[0];
    regs[1]  = state[1];
    regs[2]  = state[2];
    regs[3]  = state[3];
    bitcount = state[4];
    latch    = state[5];
}

static void map001_init(rom_t *cart)
{
    prg_banks = cart->prg_rom_banks / 2;
    bitcount = 0;
    latch = 0;

    regs[0] = 0x1F;
    regs[1] = 0x00;
    regs[2] = 0x00;
    regs[3] = 0x00;

    update_mirror();
    update_chr();
    update_prg();
}


mapintf_t map1_intf =
{
    .number     = 1,
    .name       = "MMC1",
    .init       = map001_init,
    .vblank     = NULL,
    .hblank     = NULL,
    .get_state  = map001_getstate,
    .set_state  = map001_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map001_write }
    },
};


// Nofrendo: map002.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** map002.c: UNROM mapper interface
**
*/




static void map002_write(uint32 address, uint8 value)
{
    mmc_bankrom(16, 0x8000, value);
}

static void map002_init(rom_t *cart)
{
    mmc_bankrom(16, 0x8000, 0);
    mmc_bankrom(16, 0xC000, MMC_LASTBANK);
}


mapintf_t map2_intf =
{
    .number     = 2,
    .name       = "UNROM",
    .init       = map002_init,
    .vblank     = NULL,
    .hblank     = NULL,
    .get_state  = NULL,
    .set_state  = NULL,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map002_write }
    },
};


// Nofrendo: map003.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** map003.c: CNROM mapper interface
**
*/




static void map003_write(uint32 address, uint8 value)
{
    mmc_bankvrom(8, 0x0000, value);
}


mapintf_t map3_intf =
{
    .number     = 3,
    .name       = "CNROM",
    .init       = NULL,
    .vblank     = NULL,
    .hblank     = NULL,
    .get_state  = NULL,
    .set_state  = NULL,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map003_write }
    },
};


// Nofrendo: map004.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** map004.c: MMC3 mapper interface
**
*/



static struct
{
    uint8 counter;
    uint8 latch;
    uint8 enabled;
} irq;

static uint32 reg8000;
static uint16 vrombase;
static bool fourscreen;


static void map004_write(uint32 address, uint8 value)
{
    switch (address & 0xE001)
    {
    case 0x8000:
        reg8000 = value;
        vrombase = (value & 0x80) ? 0x1000 : 0x0000;
        mmc_bankrom(8, (value & 0x40) ? 0x8000 : 0xC000, -2);
        break;

    case 0x8001:
        switch (reg8000 & 0x07)
        {
        case 0:
            value &= 0xFE;
            mmc_bankvrom(1, vrombase ^ 0x0000, value);
            mmc_bankvrom(1, vrombase ^ 0x0400, value + 1);
            break;

        case 1:
            value &= 0xFE;
            mmc_bankvrom(1, vrombase ^ 0x0800, value);
            mmc_bankvrom(1, vrombase ^ 0x0C00, value + 1);
            break;

        case 2:
            mmc_bankvrom(1, vrombase ^ 0x1000, value);
            break;

        case 3:
            mmc_bankvrom(1, vrombase ^ 0x1400, value);
            break;

        case 4:
            mmc_bankvrom(1, vrombase ^ 0x1800, value);
            break;

        case 5:
            mmc_bankvrom(1, vrombase ^ 0x1C00, value);
            break;

        case 6:
            mmc_bankrom(8, (reg8000 & 0x40) ? 0xC000 : 0x8000, value);
            break;

        case 7:
            mmc_bankrom(8, 0xA000, value);
            break;
        }
        break;

    case 0xA000:
        if (fourscreen)
            ppu_setmirroring(PPU_MIRROR_FOUR);
        else if (value & 1)
            ppu_setmirroring(PPU_MIRROR_HORI);
        else
            ppu_setmirroring(PPU_MIRROR_VERT);
        break;

    case 0xA001:
        /* Save RAM enable / disable */
        /* Messes up Startropics I/II if implemented -- bah */
        break;

    case 0xC000:
        irq.latch = value; //  - 1
        break;

    case 0xC001:
        irq.counter = 0; // Trigger reload
        break;

    case 0xE000:
        irq.enabled = false;
        break;

    case 0xE001:
        irq.enabled = true;
        break;

    default:
        MESSAGE_DEBUG("map004: unhandled write: address=%p, value=0x%x\n", (void*)address, value);
        break;
    }
}

static void map_hblank(nes_t *nes)
{
    if (nes->scanline > 240)
        return;

    if (!ppu_enabled())
        return;

    if (irq.counter == 0)
        irq.counter = irq.latch;
    else
        irq.counter--;

    if (irq.enabled && irq.counter == 0)
        nes6502_irq();
}

static void map004_getstate(uint8 *state)
{
    state[0] = irq.counter;
    state[1] = irq.latch;
    state[2] = irq.enabled;
    state[3] = reg8000;
}

static void map004_setstate(uint8 *state)
{
    irq.counter =state[0];
    irq.latch = state[1];
    irq.enabled = state[2];
    map004_write(0x8000, state[3]);
}

static void map004_init(rom_t *cart)
{
    irq.enabled = irq.counter = irq.latch = 0;
    reg8000 = vrombase = 0;
    fourscreen = cart->fourscreen;

    // This is a very bad, and hopefully temporary, hack.
    if (cart->mapper_number != 4)
    {
        if (cart->chr_rom_banks > 0)
        {
            MESSAGE_INFO("Using MMC3 variant, growing CHR-RAM to match CHR-ROM...\n");
            cart->chr_ram = (uint8*)realloc(cart->chr_ram, 0x2000 * cart->chr_rom_banks);
            cart->chr_ram_banks = cart->chr_rom_banks;
            // This will prevent re-triggering on reset as well as make CHR_ANY=>CHR_RAM
            cart->chr_rom_banks = 0;
        }
        memcpy(cart->chr_ram, cart->chr_rom, 0x2000 * cart->chr_ram_banks);
        mmc_bankchr(8, 0x0000, 0, CHR_RAM);
    }
}


mapintf_t map4_intf =
{
    .number     = 4,
    .name       = "MMC3",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map74_intf =
{
    .number     = 74,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map119_intf =
{
    .number     = 119,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map176_intf =
{
    .number     = 176,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map191_intf =
{
    .number     = 191,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map192_intf =
{
    .number     = 192,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map194_intf =
{
    .number     = 194,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


mapintf_t map195_intf =
{
    .number     = 195,
    .name       = "MMC3-Alt",
    .init       = map004_init,
    .vblank     = NULL,
    .hblank     = map_hblank,
    .get_state  = map004_getstate,
    .set_state  = map004_setstate,
    .mem_read   = {},
    .mem_write  = {
        { 0x8000, 0xFFFF, map004_write }
    },
};


// Nofrendo: apu.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/apu.c: Sound emulation (APU)
**
*/



#define APU_VOLUME_DECAY(x)  ((x) -= ((x) >> 7))

/* Runtime settings */
#define OPT(n) (apu.options[(n)])

/* active APU */
static apu_t apu;

/* vblank length table used for rectangles, triangle, noise */
static const uint8 vbl_length[32] =
{
    5, 127,
   10,   1,
   19,   2,
   40,   3,
   80,   4,
   30,   5,
    7,   6,
   13,   7,
    6,   8,
   12,   9,
   24,  10,
   48,  11,
   96,  12,
   36,  13,
    8,  14,
   16,  15
};

/* frequency limit of rectangle channels */
static const int freq_limit[8] =
{
   0x3FF, 0x555, 0x666, 0x71C, 0x787, 0x7C1, 0x7E0, 0x7F0
};

/* noise frequency lookup table */
static const int noise_freq[16] =
{
     4,    8,   16,   32,   64,   96,  128,  160,
   202,  254,  380,  508,  762, 1016, 2034, 4068
};

/* DMC transfer freqs */
static const int dmc_clocks[16] =
{
   428, 380, 340, 320, 286, 254, 226, 214,
   190, 160, 142, 128, 106,  85,  72,  54
};

/* ratios of pos/neg pulse for rectangle waves */
static const int duty_flip[4] = { 2, 4, 8, 12 };


void apu_fc_advance(int cycles)
{
   // https://wiki.nesdev.com/w/index.php/APU_Frame_Counter
   const int int_period = 4 * 7457;

   apu.fc.cycles += cycles;
   // apu.fc.step = cycles / 7457;

   if (apu.fc.cycles >= int_period)
   {
      apu.fc.cycles -= int_period;
      // apu.fc.cycles = 0;

      if ((apu.fc.state & 0xC0) == 0)
      {
         apu.fc.irq_occurred = true;

         if (!apu.fc.disable_irq)
            nes6502_irq();
      }
   }
}

void apu_setcontext(const apu_t *src)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

void apu_getcontext(apu_t *dest)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

static void apu_build_luts(int num_samples)
{
   /* lut used for enveloping and frequency sweeps */
   for (int i = 0; i < 16; i++)
      apu.decay_lut[i] = num_samples * (i + 1);

   /* used for note length, based on vblank and size of audio buffer */
   for (int i = 0; i < 32; i++)
      apu.vbl_lut[i] = vbl_length[i] * num_samples;

   /* triangle wave channel's linear length table */
   for (int i = 0; i < 128; i++)
      apu.trilength_lut[i] = (int) (0.25 * i * num_samples);
}

/* RECTANGLE WAVE
** ==============
** reg0: 0-3=volume, 4=envelope, 5=hold, 6-7=duty cycle
** reg1: 0-2=sweep shifts, 3=sweep inc/dec, 4-6=sweep length, 7=sweep on
** reg2: 8 bits of freq
** reg3: 0-2=high freq, 7-4=vbl length counter
*/
#define  APU_MAKE_RECTANGLE(ch) \
static inline int apu_rectangle_##ch(void) \
{ \
   int output, total, num_times; \
\
   APU_VOLUME_DECAY(apu.rectangle[ch].output_vol); \
\
   if (!apu.rectangle[ch].enabled || apu.rectangle[ch].vbl_length == 0) \
      return apu.rectangle[ch].output_vol; \
\
   /* vbl length counter */ \
   if (!apu.rectangle[ch].holdnote) \
      apu.rectangle[ch].vbl_length--; \
\
   /* envelope decay at a rate of (env_delay + 1) / 240 secs */ \
   apu.rectangle[ch].env_phase -= 4; /* 240/60 */ \
   while (apu.rectangle[ch].env_phase < 0) \
   { \
      apu.rectangle[ch].env_phase += apu.rectangle[ch].env_delay; \
\
      if (apu.rectangle[ch].holdnote) \
         apu.rectangle[ch].env_vol = (apu.rectangle[ch].env_vol + 1) & 0x0F; \
      else if (apu.rectangle[ch].env_vol < 0x0F) \
         apu.rectangle[ch].env_vol++; \
   } \
\
   /* TODO: find true relation of freq_limit to register values */ \
   if (apu.rectangle[ch].freq < 8 \
       || (false == apu.rectangle[ch].sweep_inc \
           && apu.rectangle[ch].freq > apu.rectangle[ch].freq_limit)) \
      return apu.rectangle[ch].output_vol; \
\
   /* frequency sweeping at a rate of (sweep_delay + 1) / 120 secs */ \
   if (apu.rectangle[ch].sweep_on && apu.rectangle[ch].sweep_shifts) \
   { \
      apu.rectangle[ch].sweep_phase -= 2; /* 120/60 */ \
      while (apu.rectangle[ch].sweep_phase < 0) \
      { \
         apu.rectangle[ch].sweep_phase += apu.rectangle[ch].sweep_delay; \
\
         if (apu.rectangle[ch].sweep_inc) /* ramp up */ \
         { \
            if (ch == 0) \
               apu.rectangle[ch].freq += ~(apu.rectangle[ch].freq >> apu.rectangle[ch].sweep_shifts); \
            else \
               apu.rectangle[ch].freq -= (apu.rectangle[ch].freq >> apu.rectangle[ch].sweep_shifts); \
         } \
         else /* ramp down */ \
         { \
            apu.rectangle[ch].freq += (apu.rectangle[ch].freq >> apu.rectangle[ch].sweep_shifts); \
         } \
      } \
   } \
\
   apu.rectangle[ch].accum -= apu.cycle_rate; \
   if (apu.rectangle[ch].accum >= 0) \
      return apu.rectangle[ch].output_vol; \
\
   if (apu.rectangle[ch].fixed_envelope) \
      output = apu.rectangle[ch].volume << 8; /* fixed volume */ \
   else \
      output = (apu.rectangle[ch].env_vol ^ 0x0F) << 8; \
\
   num_times = total = 0; \
\
   while (apu.rectangle[ch].accum < 0) \
   { \
      apu.rectangle[ch].accum += apu.rectangle[ch].freq + 1; \
      apu.rectangle[ch].adder = (apu.rectangle[ch].adder + 1) & 0x0F; \
\
      if (apu.rectangle[ch].adder < apu.rectangle[ch].duty_flip) \
         total += output; \
      else \
         total -= output; \
\
      num_times++; \
   } \
\
   apu.rectangle[ch].output_vol = total / num_times; \
   return apu.rectangle[ch].output_vol; \
}

/* generate the functions */
APU_MAKE_RECTANGLE(0)
APU_MAKE_RECTANGLE(1)


/* TRIANGLE WAVE
** =============
** reg0: 7=holdnote, 6-0=linear length counter
** reg2: low 8 bits of frequency
** reg3: 7-3=length counter, 2-0=high 3 bits of frequency
*/
static inline int apu_triangle(void)
{
   APU_VOLUME_DECAY(apu.triangle.output_vol);

   if (!apu.triangle.enabled || apu.triangle.vbl_length == 0)
      goto output;

   if (apu.triangle.counter_started)
   {
      if (apu.triangle.linear_length > 0)
         apu.triangle.linear_length--;
      if (apu.triangle.vbl_length && false == apu.triangle.holdnote)
         apu.triangle.vbl_length--;
   }
   else if (false == apu.triangle.holdnote && apu.triangle.write_latency)
   {
      if (--apu.triangle.write_latency == 0)
         apu.triangle.counter_started = true;
   }

   if (apu.triangle.linear_length == 0 || apu.triangle.freq < 4) /* inaudible */
      goto output;

   apu.triangle.accum -= apu.cycle_rate; \
   while (apu.triangle.accum < 0)
   {
      apu.triangle.accum += apu.triangle.freq;
      apu.triangle.adder = (apu.triangle.adder + 1) & 0x1F;

      if (apu.triangle.adder & 0x10)
         apu.triangle.output_vol -= (2 << 8);
      else
         apu.triangle.output_vol += (2 << 8);
   }

output:
   return (apu.triangle.output_vol + (apu.triangle.output_vol >> 2));
}


/* WHITE NOISE CHANNEL
** ===================
** reg0: 0-3=volume, 4=envelope, 5=hold
** reg2: 7=small(93 byte) sample,3-0=freq lookup
** reg3: 7-4=vbl length counter
*/
static inline int apu_noise(void)
{
   int outvol = 0;
   int num_times = 0;
   int total = 0;

   APU_VOLUME_DECAY(apu.noise.output_vol);

   if (!apu.noise.enabled || apu.noise.vbl_length == 0)
      goto output;

   /* vbl length counter */
   if (!apu.noise.holdnote)
      apu.noise.vbl_length--;

   /* envelope decay at a rate of (env_delay + 1) / 240 secs */
   apu.noise.env_phase -= 4; /* 240/60 */
   while (apu.noise.env_phase < 0)
   {
      apu.noise.env_phase += apu.noise.env_delay;

      if (apu.noise.holdnote)
         apu.noise.env_vol = (apu.noise.env_vol + 1) & 0x0F;
      else if (apu.noise.env_vol < 0x0F)
         apu.noise.env_vol++;
   }

   apu.noise.accum -= apu.cycle_rate;

   if (apu.noise.accum >= 0)
      goto output;

   if (apu.noise.fixed_envelope)
      outvol = apu.noise.volume << 8; /* fixed volume */
   else
      outvol = (apu.noise.env_vol ^ 0x0F) << 8;

   /* emulation of the 15-bit shift register the
   ** NES uses to generate pseudo-random series
   ** for the white noise channel
   */
   while (apu.noise.accum < 0)
   {
      int sreg = apu.noise.shift_reg;
      int tap = (sreg & apu.noise.xor_tap) ? 1 : 0;
      int bit0 = sreg & 1;
      int bit14 = (bit0 ^ tap);

      total += (bit0 ^ 1) ? outvol : -outvol;
      num_times++;

      apu.noise.shift_reg = (bit14 << 14) | (sreg >> 1);
      apu.noise.accum += apu.noise.freq;
   }

   outvol = total / num_times;

   apu.noise.output_vol = outvol;

output:
   return ((apu.noise.output_vol + apu.noise.output_vol + apu.noise.output_vol) >> 2);
}


static inline void apu_dmcreload(void)
{
   apu.dmc.address = apu.dmc.cached_addr;
   apu.dmc.dma_length = apu.dmc.cached_dmalength;
   apu.dmc.irq_occurred = false;
}

/* DELTA MODULATION CHANNEL
** =========================
** reg0: 7=irq gen, 6=looping, 3-0=pointer to clock table
** reg1: output dc level, 6 bits unsigned
** reg2: 8 bits of 64-byte aligned address offset : $C000 + (value * 64)
** reg3: length, (value * 16) + 1
*/
static inline int apu_dmc(void)
{
   APU_VOLUME_DECAY(apu.dmc.output_vol);

   /* only process when channel is alive */
   if (apu.dmc.dma_length)
   {
      apu.dmc.accum -= apu.cycle_rate;

      while (apu.dmc.accum < 0)
      {
         apu.dmc.accum += apu.dmc.freq;

         int delta_bit = (apu.dmc.dma_length & 7) ^ 7;

         if (7 == delta_bit)
         {
            apu.dmc.cur_byte = mem_getbyte(apu.dmc.address);

            /* steal a cycle from CPU*/
            nes6502_burn(1);

            /* prevent wraparound */
            if (0xFFFF == apu.dmc.address)
               apu.dmc.address = 0x8000;
            else
               apu.dmc.address++;
         }

         if (--apu.dmc.dma_length == 0)
         {
            /* if loop bit set, we're cool to retrigger sample */
            if (apu.dmc.looping)
            {
               apu_dmcreload();
            }
            else
            {
               /* check to see if we should generate an irq */
               if (apu.dmc.irq_gen)
               {
                  apu.dmc.irq_occurred = true;
                  nes6502_irq();
               }

               /* bodge for timestamp queue */
               apu.dmc.enabled = false;
               break;
            }
         }

         /* positive delta */
         if (apu.dmc.cur_byte & (1 << delta_bit))
         {
            if (apu.dmc.regs[1] < 0x7D)
            {
               apu.dmc.regs[1] += 2;
               apu.dmc.output_vol += (2 << 8);
            }
         }
         /* negative delta */
         else
         {
            if (apu.dmc.regs[1] > 1)
            {
               apu.dmc.regs[1] -= 2;
               apu.dmc.output_vol -= (2 << 8);
            }
         }
      }
   }

   return ((apu.dmc.output_vol + apu.dmc.output_vol + apu.dmc.output_vol) >> 2);
}


void apu_write(uint32 address, uint8 value)
{
   int chan;

   switch (address)
   {
   /* rectangles */
   case APU_WRA0:
   case APU_WRB0:
      chan = (address & 4) >> 2;
      apu.rectangle[chan].regs[0] = value;
      apu.rectangle[chan].volume = value & 0x0F;
      apu.rectangle[chan].env_delay = apu.decay_lut[value & 0x0F];
      apu.rectangle[chan].holdnote = (value >> 5) & 1;
      apu.rectangle[chan].fixed_envelope = (value >> 4) & 1;
      apu.rectangle[chan].duty_flip = duty_flip[value >> 6];
      break;

   case APU_WRA1:
   case APU_WRB1:
      chan = (address & 4) >> 2;
      apu.rectangle[chan].regs[1] = value;
      apu.rectangle[chan].sweep_on = (value >> 7) & 1;
      apu.rectangle[chan].sweep_shifts = value & 7;
      apu.rectangle[chan].sweep_delay = apu.decay_lut[(value >> 4) & 7];
      apu.rectangle[chan].sweep_inc = (value >> 3) & 1;
      apu.rectangle[chan].freq_limit = freq_limit[value & 7];
      break;

   case APU_WRA2:
   case APU_WRB2:
      chan = (address & 4) >> 2;
      apu.rectangle[chan].regs[2] = value;
      apu.rectangle[chan].freq = (apu.rectangle[chan].freq & ~0xFF) | value;
      break;

   case APU_WRA3:
   case APU_WRB3:
      chan = (address & 4) >> 2;
      apu.rectangle[chan].regs[3] = value;
      apu.rectangle[chan].vbl_length = apu.vbl_lut[value >> 3];
      apu.rectangle[chan].env_vol = 0;
      apu.rectangle[chan].freq = ((value & 7) << 8) | (apu.rectangle[chan].freq & 0xFF);
      apu.rectangle[chan].adder = 0;
      break;

   /* triangle */
   case APU_WRC0:
      apu.triangle.regs[0] = value;
      apu.triangle.holdnote = (value >> 7) & 1;

      if (false == apu.triangle.counter_started && apu.triangle.vbl_length)
         apu.triangle.linear_length = apu.trilength_lut[value & 0x7F];

      break;

   case APU_WRC2:
      apu.triangle.regs[1] = value;
      apu.triangle.freq = (((apu.triangle.regs[2] & 7) << 8) + value) + 1;
      break;

   case APU_WRC3:

      apu.triangle.regs[2] = value;

      /* this is somewhat of a hack.  there appears to be some latency on
      ** the Real Thing between when trireg0 is written to and when the
      ** linear length counter actually begins its countdown.  we want to
      ** prevent the case where the program writes to the freq regs first,
      ** then to reg 0, and the counter accidentally starts running because
      ** of the sound queue's timestamp processing.
      **
      ** set latency to a couple hundred cycles -- should be plenty of time
      ** for the 6502 code to do a couple of table dereferences and load up
      ** the other triregs
      */
      apu.triangle.write_latency = (int) (228 / apu.cycle_rate);
      apu.triangle.freq = (((value & 7) << 8) + apu.triangle.regs[1]) + 1;
      apu.triangle.vbl_length = apu.vbl_lut[value >> 3];
      apu.triangle.counter_started = false;
      apu.triangle.linear_length = apu.trilength_lut[apu.triangle.regs[0] & 0x7F];
      break;

   /* noise */
   case APU_WRD0:
      apu.noise.regs[0] = value;
      apu.noise.env_delay = apu.decay_lut[value & 0x0F];
      apu.noise.holdnote = (value >> 5) & 1;
      apu.noise.fixed_envelope = (value >> 4) & 1;
      apu.noise.volume = value & 0x0F;
      break;

   case APU_WRD2:
      apu.noise.regs[1] = value;
      apu.noise.freq = noise_freq[value & 0x0F];
      apu.noise.xor_tap = (value & 0x80) ? 0x40: 0x02;
      break;

   case APU_WRD3:
      apu.noise.regs[2] = value;
      apu.noise.vbl_length = apu.vbl_lut[value >> 3];
      apu.noise.env_vol = 0; /* reset envelope */
      break;

   /* DMC */
   case APU_WRE0:
      apu.dmc.regs[0] = value;
      apu.dmc.freq = dmc_clocks[value & 0x0F];
      apu.dmc.looping = (value >> 6) & 1;

      if (value & 0x80)
      {
         apu.dmc.irq_gen = true;
      }
      else
      {
         apu.dmc.irq_gen = false;
         apu.dmc.irq_occurred = false;
      }
      break;

   case APU_WRE1: /* 7-bit DAC */
      /* add the _delta_ between written value and
      ** current output level of the volume reg
      */
      value &= 0x7F; /* bit 7 ignored */
      apu.dmc.output_vol += ((value - apu.dmc.regs[1]) << 8);
      apu.dmc.regs[1] = value;
      break;

   case APU_WRE2:
      apu.dmc.regs[2] = value;
      apu.dmc.cached_addr = 0xC000 + (uint16) (value << 6);
      break;

   case APU_WRE3:
      apu.dmc.regs[3] = value;
      apu.dmc.cached_dmalength = ((value << 4) + 1) << 3;
      break;

   case APU_SMASK:
      /* bodge for timestamp queue */
      apu.dmc.enabled = (value >> 4) & 1;
      apu.control_reg = value;

      for (chan = 0; chan < 2; chan++)
      {
         if (value & (1 << chan))
         {
            apu.rectangle[chan].enabled = true;
         }
         else
         {
            apu.rectangle[chan].enabled = false;
            apu.rectangle[chan].vbl_length = 0;
         }
      }

      if (value & 0x04)
      {
         apu.triangle.enabled = true;
      }
      else
      {
         apu.triangle.enabled = false;
         apu.triangle.vbl_length = 0;
         apu.triangle.linear_length = 0;
         apu.triangle.counter_started = false;
         apu.triangle.write_latency = 0;
      }

      if (value & 0x08)
      {
         apu.noise.enabled = true;
      }
      else
      {
         apu.noise.enabled = false;
         apu.noise.vbl_length = 0;
      }

      if (value & 0x10)
      {
         if (apu.dmc.dma_length == 0)
            apu_dmcreload();
      }
      else
      {
         apu.dmc.dma_length = 0;
      }

      apu.dmc.irq_occurred = false;
      break;

   case APU_FRAME_IRQ: /* frame IRQ control */
      apu.fc.state = value;
      apu.fc.cycles = 0; // 3-4 cpu cycles before reset
      apu.fc.irq_occurred = false;
      break;

      /* unused, but they get hit in some mem-clear loops */
   case 0x4009:
   case 0x400D:
      break;

   default:
      break;
   }
}

/* Read from $4000-$4017 */
uint8 apu_read(uint32 address)
{
   uint8 value;

   switch (address)
   {
   case APU_SMASK:
      value = 0;
      /* Return 1 in 0-5 bit pos if a channel is playing */
      if (apu.rectangle[0].enabled && apu.rectangle[0].vbl_length)
         value |= 0x01;
      if (apu.rectangle[1].enabled && apu.rectangle[1].vbl_length)
         value |= 0x02;
      if (apu.triangle.enabled && apu.triangle.vbl_length)
         value |= 0x04;
      if (apu.noise.enabled && apu.noise.vbl_length)
         value |= 0x08;

      /* bodge for timestamp queue */
      if (apu.dmc.enabled)
         value |= 0x10;

      if (apu.dmc.irq_occurred)
         value |= 0x80;

      if (apu.fc.irq_occurred) {
         value |= 0x40;
         apu.fc.irq_occurred = false;
      }

      break;

   default:
      value = (address >> 8); /* heavy capacitance on data bus */
      break;
   }

   return value;
}

void apu_process(short *buffer, size_t num_samples, bool stereo)
{
   int prev_sample = apu.prev_sample;

   if (!buffer)
      return;

   while (num_samples--)
   {
      int accum = 0;

      // if (OPT(APU_CHANNEL1_EN))
         accum += apu_rectangle_0();
      // if (OPT(APU_CHANNEL2_EN))
         accum += apu_rectangle_1();
      // if (OPT(APU_CHANNEL3_EN))
         accum += apu_triangle();
      // if (OPT(APU_CHANNEL4_EN))
         accum += apu_noise();
      // if (OPT(APU_CHANNEL5_EN))
         accum += apu_dmc();
      if (apu.ext) // && OPT(APU_CHANNEL6_EN))
         accum += apu.ext->process();

      /* do any filtering */
      if (OPT(APU_FILTER_TYPE) == APU_FILTER_WEIGHTED)
      {
         accum = (accum + accum + accum + prev_sample) >> 2;
      }
      else if (OPT(APU_FILTER_TYPE) == APU_FILTER_LOWPASS)
      {
         accum += prev_sample;
         accum >>= 1;
      }
      prev_sample = accum;

      /* do clipping */
      if (accum > 0x7FFF)
         accum = 0x7FFF;
      else if (accum < -0x8000)
         accum = -0x8000;

      /* signed 16-bit output */
      *buffer++ = (short) accum;

      if (stereo)
         *buffer++ = (short) accum;

      // Advance frame counter
      // apu_fc_advance(apu.cycle_rate);
   }

   apu.prev_sample = prev_sample;
}

void apu_emulate(void)
{
   // Run for one frame
   apu_process(apu.buffer, apu.samples_per_frame, apu.stereo);
}

void apu_setopt(apu_option_t n, int val)
{
   // Some options need special care
   switch (n)
   {
      default:
      break;
   }

   apu.options[n] = val;
}

int apu_getopt(apu_option_t n)
{
   return apu.options[n];
}

void apu_reset(void)
{
   /* Update region if needed */
   nes_t *nes = nes_getptr();
   apu.samples_per_frame = apu.sample_rate / nes->refresh_rate;
   apu.cycle_rate = (float)nes->cpu_clock / apu.sample_rate;
   apu.noise.shift_reg = 0x4000;
   apu_build_luts(apu.samples_per_frame);

   /* initialize all channel members */
   for (uint32 addr = 0x4000; addr <= 0x4013; addr++)
      apu_write(addr, 0);

   apu_write(APU_SMASK, 0x00);
   apu_write(APU_FRAME_IRQ, 0x80); // nesdev wiki says this should be 0, but it seems to work better disabled

   if (apu.ext && apu.ext->reset)
      apu.ext->reset();
}

apu_t *apu_init(int sample_rate, bool stereo)
{
   memset(&apu, 0, sizeof(apu_t));

   apu.buffer = (short*)calloc(sample_rate / 50 + 2, stereo ? 4 : 2);
   apu.sample_rate = sample_rate;
   apu.stereo = stereo;
   apu.ext = NULL;

   apu_setopt(APU_FILTER_TYPE, APU_FILTER_WEIGHTED);
   apu_setopt(APU_CHANNEL1_EN, true);
   apu_setopt(APU_CHANNEL2_EN, true);
   apu_setopt(APU_CHANNEL3_EN, true);
   apu_setopt(APU_CHANNEL4_EN, true);
   apu_setopt(APU_CHANNEL5_EN, true);
   apu_setopt(APU_CHANNEL6_EN, true);

   return &apu;
}

void apu_shutdown(void)
{
   free(apu.buffer);
   apu.buffer = NULL;
}

void apu_setext(const apuext_t *ext)
{
   apu.ext = ext;
}


// Nofrendo: cpu.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/cpu.c: CPU emulation (2A03, 6502-like)
**
*/



/* internal CPU context */
static nes6502_t cpu;

// #define NES6502_JUMPTABLE
#define NES6502_FASTMEM


#define ADD_CYCLES(x) \
{ \
   remaining_cycles -= (x); \
}

/*
** Check to see if an index reg addition overflowed to next page
*/
#define PAGE_CROSS_CHECK(addr, reg) \
{ \
   if ((reg) > (uint8) (addr)) \
      ADD_CYCLES(1); \
}

#define EMPTY_READ(value)  /* empty */

/*
** Addressing mode macros
*/

/* Immediate */
#define IMMEDIATE_BYTE(value) \
{ \
   value = fast_readbyte(PC++); \
}

/* Absolute */
#define ABSOLUTE_ADDR(address) \
{ \
   address = fast_readword(PC); \
   PC += 2; \
}

#define ABSOLUTE(address, value) \
{ \
   ABSOLUTE_ADDR(address); \
   value = readbyte(address); \
}

#define ABSOLUTE_BYTE(value) \
{ \
   ABSOLUTE(temp, value); \
}

/* Absolute indexed X */
#define ABS_IND_X_ADDR(address) \
{ \
   ABSOLUTE_ADDR(address); \
   address = (address + X) & 0xFFFF; \
}

#define ABS_IND_X(address, value) \
{ \
   ABS_IND_X_ADDR(address); \
   value = readbyte(address); \
}

#define ABS_IND_X_BYTE(value) \
{ \
   ABS_IND_X(temp, value); \
}

/* special page-cross check version for read instructions */
#define ABS_IND_X_BYTE_READ(value) \
{ \
   ABS_IND_X_ADDR(temp); \
   PAGE_CROSS_CHECK(temp, X); \
   value = readbyte(temp); \
}

/* Absolute indexed Y */
#define ABS_IND_Y_ADDR(address) \
{ \
   ABSOLUTE_ADDR(address); \
   address = (address + Y) & 0xFFFF; \
}

#define ABS_IND_Y(address, value) \
{ \
   ABS_IND_Y_ADDR(address); \
   value = readbyte(address); \
}

#define ABS_IND_Y_BYTE(value) \
{ \
   ABS_IND_Y(temp, value); \
}

/* special page-cross check version for read instructions */
#define ABS_IND_Y_BYTE_READ(value) \
{ \
   ABS_IND_Y_ADDR(temp); \
   PAGE_CROSS_CHECK(temp, Y); \
   value = readbyte(temp); \
}

/* Zero-page */
#define ZERO_PAGE_ADDR(address) \
{ \
   IMMEDIATE_BYTE(address); \
}

#define ZERO_PAGE(address, value) \
{ \
   ZERO_PAGE_ADDR(address); \
   value = ZP_READBYTE(address); \
}

#define ZERO_PAGE_BYTE(value) \
{ \
   ZERO_PAGE(btemp, value); \
}

/* Zero-page indexed X */
#define ZP_IND_X_ADDR(address) \
{ \
   ZERO_PAGE_ADDR(address); \
   address += X; \
}

#define ZP_IND_X(address, value) \
{ \
   ZP_IND_X_ADDR(address); \
   value = ZP_READBYTE(address); \
}

#define ZP_IND_X_BYTE(value) \
{ \
   ZP_IND_X(btemp, value); \
}

/* Zero-page indexed Y */
/* Not really an addressing mode, just for LDx/STx */
#define ZP_IND_Y_ADDR(address) \
{ \
   ZERO_PAGE_ADDR(address); \
   address += Y; \
}

#define ZP_IND_Y_BYTE(value) \
{ \
   ZP_IND_Y_ADDR(btemp); \
   value = ZP_READBYTE(btemp); \
}

/* Indexed indirect */
#define INDIR_X_ADDR(address) \
{ \
   ZERO_PAGE_ADDR(btemp); \
   btemp += X; \
   address = ZP_READWORD(btemp); \
}

#define INDIR_X(address, value) \
{ \
   INDIR_X_ADDR(address); \
   value = readbyte(address); \
}

#define INDIR_X_BYTE(value) \
{ \
   INDIR_X(temp, value); \
}

/* Indirect indexed */
#define INDIR_Y_ADDR(address) \
{ \
   ZERO_PAGE_ADDR(btemp); \
   address = (ZP_READWORD(btemp) + Y) & 0xFFFF; \
}

#define INDIR_Y(address, value) \
{ \
   INDIR_Y_ADDR(address); \
   value = readbyte(address); \
}

#define INDIR_Y_BYTE(value) \
{ \
   INDIR_Y(temp, value); \
}

/* special page-cross check version for read instructions */
#define INDIR_Y_BYTE_READ(value) \
{ \
   INDIR_Y_ADDR(temp); \
   PAGE_CROSS_CHECK(temp, Y); \
   value = readbyte(temp); \
}



/* Stack push/pull */
#define PUSH(value)             cpu.stack[S--] = (uint8) (value)
#define PULL()                  cpu.stack[++S]


/*
** flag register helper macros
*/

/* Theory: Z and N flags are set in just about every
** instruction, so we will just store the value in those
** flag variables, and mask out the irrelevant data when
** we need to check them (branches, etc).  This makes the
** zero flag only really be 'set' when z_flag == 0.
** The rest of the flags are stored as true booleans.
*/

/* Scatter flags to separate variables */
#define SCATTER_FLAGS(value) \
{ \
   n_flag = (value) & N_FLAG; \
   v_flag = (value) & V_FLAG; \
   b_flag = (value) & B_FLAG; \
   d_flag = (value) & D_FLAG; \
   i_flag = (value) & I_FLAG; \
   z_flag = (0 == ((value) & Z_FLAG)); \
   c_flag = (value) & C_FLAG; \
}

/* Combine flags into flag register */
#define COMBINE_FLAGS() \
( \
   (n_flag & N_FLAG) \
   | (v_flag ? V_FLAG : 0) \
   | R_FLAG \
   | (b_flag ? B_FLAG : 0) \
   | (d_flag ? D_FLAG : 0) \
   | (i_flag ? I_FLAG : 0) \
   | (z_flag ? 0 : Z_FLAG) \
   | c_flag \
)

/* Set N and Z flags based on given value */
#define SET_NZ_FLAGS(value)     n_flag = z_flag = (value);

/* For BCC, BCS, BEQ, BMI, BNE, BPL, BVC, BVS */
#define RELATIVE_BRANCH(condition) \
{ \
   if (condition) \
   { \
      IMMEDIATE_BYTE(btemp); \
      if (((int8) btemp + (PC & 0x00FF)) & 0x100) \
         ADD_CYCLES(1); \
      ADD_CYCLES(3); \
      PC += (int8) btemp; \
   } \
   else \
   { \
      PC++; \
      ADD_CYCLES(2); \
   } \
}

#define JUMP(address) \
{ \
   PC = readword(address); \
}

/*
** Interrupt macros
*/
#define NMI_PROC() \
{ \
   PUSH(PC >> 8); \
   PUSH(PC & 0xFF); \
   b_flag = 0; \
   PUSH(COMBINE_FLAGS()); \
   i_flag = 1; \
   JUMP(NMI_VECTOR); \
}

#define IRQ_PROC() \
{ \
   PUSH(PC >> 8); \
   PUSH(PC & 0xFF); \
   b_flag = 0; \
   PUSH(COMBINE_FLAGS()); \
   i_flag = 1; \
   JUMP(IRQ_VECTOR); \
}

#define PENDING_IRQ_PROC() \
{ \
   if (0 == i_flag && cpu.int_pending && remaining_cycles > 0) \
   { \
      cpu.int_pending = 0; \
      IRQ_PROC(); \
      ADD_CYCLES(INT_CYCLES); \
   } \
}

/*
** Instruction macros
*/

/* Warning! NES CPU has no decimal mode, so by default this does no BCD! */
#define ADC(cycles, read_func) \
{ \
   read_func(data); \
   temp = A + data + c_flag; \
   c_flag = (temp >> 8) & 1; \
   v_flag = ((~(A ^ data)) & (A ^ temp) & 0x80); \
   A = (uint8) temp; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define ANC(cycles, read_func) \
{ \
   read_func(data); \
   A &= data; \
   c_flag = (n_flag & N_FLAG) >> 7; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define AND(cycles, read_func) \
{ \
   read_func(data); \
   A &= data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define ANE(cycles, read_func) \
{ \
   read_func(data); \
   A = (A | 0xEE) & X & data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define ARR(cycles, read_func) \
{ \
   read_func(data); \
   data &= A; \
   A = (data >> 1) | (c_flag << 7); \
   SET_NZ_FLAGS(A); \
   c_flag = (A & 0x40) >> 6; \
   v_flag = ((A >> 6) ^ (A >> 5)) & 1; \
   ADD_CYCLES(cycles); \
}

#define ASL(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   c_flag = data >> 7; \
   data <<= 1; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define ASL_A() \
{ \
   c_flag = A >> 7; \
   A <<= 1; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(2); \
}

/* undocumented */
#define ASR(cycles, read_func) \
{ \
   read_func(data); \
   data &= A; \
   c_flag = data & 1; \
   A = data >> 1; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define BCC() \
{ \
   RELATIVE_BRANCH(0 == c_flag); \
}

#define BCS() \
{ \
   RELATIVE_BRANCH(0 != c_flag); \
}

#define BEQ() \
{ \
   RELATIVE_BRANCH(0 == z_flag); \
}

/* bit 7/6 of data move into N/V flags */
#define NES_CPU_BIT(cycles, read_func) \
{ \
   read_func(data); \
   n_flag = data; \
   v_flag = data & V_FLAG; \
   z_flag = data & A; \
   ADD_CYCLES(cycles); \
}

#define BMI() \
{ \
   RELATIVE_BRANCH(n_flag & N_FLAG); \
}

#define BNE() \
{ \
   RELATIVE_BRANCH(0 != z_flag); \
}

#define BPL() \
{ \
   RELATIVE_BRANCH(0 == (n_flag & N_FLAG)); \
}

/* Software interrupt type thang */
#define BRK() \
{ \
   PC++; \
   PUSH(PC >> 8); \
   PUSH(PC & 0xFF); \
   b_flag = 1; \
   PUSH(COMBINE_FLAGS()); \
   i_flag = 1; \
   JUMP(IRQ_VECTOR); \
   ADD_CYCLES(7); \
}

#define BVC() \
{ \
   RELATIVE_BRANCH(0 == v_flag); \
}

#define BVS() \
{ \
   RELATIVE_BRANCH(0 != v_flag); \
}

#define CLC() \
{ \
   c_flag = 0; \
   ADD_CYCLES(2); \
}

#define CLD() \
{ \
   d_flag = 0; \
   ADD_CYCLES(2); \
}

#define CLI() \
{ \
   i_flag = 0; \
   ADD_CYCLES(2); \
   PENDING_IRQ_PROC(); \
}

#define CLV() \
{ \
   v_flag = 0; \
   ADD_CYCLES(2); \
}

/* C is clear when data > A */
#define NES_CPU_COMPARE(reg, value) \
{ \
   temp = (reg) - (value); \
   c_flag = ((temp & 0x100) >> 8) ^ 1; \
   SET_NZ_FLAGS((uint8) temp); \
}

#define CMP(cycles, read_func) \
{ \
   read_func(data); \
   NES_CPU_COMPARE(A, data); \
   ADD_CYCLES(cycles); \
}

#define CPX(cycles, read_func) \
{ \
   read_func(data); \
   NES_CPU_COMPARE(X, data); \
   ADD_CYCLES(cycles); \
}

#define CPY(cycles, read_func) \
{ \
   read_func(data); \
   NES_CPU_COMPARE(Y, data); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define DCP(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   data--; \
   write_func(addr, data); \
   CMP(cycles, EMPTY_READ); \
}

#define NES_CPU_DEC(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   data--; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define DEX() \
{ \
   X--; \
   SET_NZ_FLAGS(X); \
   ADD_CYCLES(2); \
}

#define DEY() \
{ \
   Y--; \
   SET_NZ_FLAGS(Y); \
   ADD_CYCLES(2); \
}

/* undocumented (double-NOP) */
#define DOP(cycles) \
{ \
   PC++; \
   ADD_CYCLES(cycles); \
}

#define EOR(cycles, read_func) \
{ \
   read_func(data); \
   A ^= data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define INC(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   data++; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define INX() \
{ \
   X++; \
   SET_NZ_FLAGS(X); \
   ADD_CYCLES(2); \
}

#define INY() \
{ \
   Y++; \
   SET_NZ_FLAGS(Y); \
   ADD_CYCLES(2); \
}

/* undocumented */
#define ISB(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   data++; \
   write_func(addr, data); \
   SBC(cycles, EMPTY_READ); \
}

#define JAM() \
{ \
   PC--; \
   cpu.jammed = true; \
   cpu.int_pending = 0; \
   ADD_CYCLES(2); \
   remaining_cycles = 0;\
}

#define JMP_INDIRECT() \
{ \
   temp = fast_readword(PC); \
   /* bug in crossing page boundaries */ \
   if (0xFF == (temp & 0xFF)) \
      PC = (readbyte(temp & 0xFF00) << 8) | readbyte(temp); \
   else \
      JUMP(temp); \
   ADD_CYCLES(5); \
}

#define JMP_ABSOLUTE() \
{ \
   JUMP(PC); \
   ADD_CYCLES(3); \
}

#define JSR() \
{ \
   PC++; \
   PUSH(PC >> 8); \
   PUSH(PC & 0xFF); \
   JUMP(PC - 1); \
   ADD_CYCLES(6); \
}

/* undocumented */
#define LAS(cycles, read_func) \
{ \
   read_func(data); \
   A = X = S = (S & data); \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define LAX(cycles, read_func) \
{ \
   read_func(A); \
   X = A; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define LDA(cycles, read_func) \
{ \
   read_func(A); \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define LDX(cycles, read_func) \
{ \
   read_func(X); \
   SET_NZ_FLAGS(X);\
   ADD_CYCLES(cycles); \
}

#define LDY(cycles, read_func) \
{ \
   read_func(Y); \
   SET_NZ_FLAGS(Y);\
   ADD_CYCLES(cycles); \
}

#define LSR(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   c_flag = data & 1; \
   data >>= 1; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define LSR_A() \
{ \
   c_flag = A & 1; \
   A >>= 1; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(2); \
}

/* undocumented */
#define LXA(cycles, read_func) \
{ \
   read_func(data); \
   A = X = ((A | 0xEE) & data); \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define NES_CPU_NOP() \
{ \
   ADD_CYCLES(2); \
}

#define ORA(cycles, read_func) \
{ \
   read_func(data); \
   A |= data; \
   SET_NZ_FLAGS(A);\
   ADD_CYCLES(cycles); \
}

#define PHA() \
{ \
   PUSH(A); \
   ADD_CYCLES(3); \
}

#define PHP() \
{ \
   /* B flag is pushed on stack as well */ \
   PUSH(COMBINE_FLAGS() | B_FLAG); \
   ADD_CYCLES(3); \
}

#define PLA() \
{ \
   A = PULL(); \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(4); \
}

#define PLP() \
{ \
   btemp = PULL(); \
   SCATTER_FLAGS(btemp); \
   ADD_CYCLES(4); \
}

/* undocumented */
#define RLA(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   btemp = c_flag; \
   c_flag = data >> 7; \
   data = (data << 1) | btemp; \
   write_func(addr, data); \
   A &= data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* 9-bit rotation (carry flag used for rollover) */
#define ROL(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   btemp = c_flag; \
   c_flag = data >> 7; \
   data = (data << 1) | btemp; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define ROL_A() \
{ \
   btemp = c_flag; \
   c_flag = A >> 7; \
   A = (A << 1) | btemp; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(2); \
}

#define ROR(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   btemp = c_flag << 7; \
   c_flag = data & 1; \
   data = (data >> 1) | btemp; \
   write_func(addr, data); \
   SET_NZ_FLAGS(data); \
   ADD_CYCLES(cycles); \
}

#define ROR_A() \
{ \
   btemp = c_flag << 7; \
   c_flag = A & 1; \
   A = (A >> 1) | btemp; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(2); \
}

/* undocumented */
#define RRA(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   btemp = c_flag << 7; \
   c_flag = data & 1; \
   data = (data >> 1) | btemp; \
   write_func(addr, data); \
   ADC(cycles, EMPTY_READ); \
}

#define RTI() \
{ \
   btemp = PULL(); \
   SCATTER_FLAGS(btemp); \
   PC = PULL(); \
   PC |= PULL() << 8; \
   ADD_CYCLES(6); \
   PENDING_IRQ_PROC(); \
}

#define RTS() \
{ \
   PC = PULL(); \
   PC = (PC | (PULL() << 8)) + 1; \
   ADD_CYCLES(6); \
}

/* undocumented */
#define SAX(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   data = A & X; \
   write_func(addr, data); \
   ADD_CYCLES(cycles); \
}

/* Warning! NES CPU has no decimal mode, so by default this does no BCD! */
#define SBC(cycles, read_func) \
{ \
   read_func(data); \
   temp = A - data - (c_flag ^ 1); \
   v_flag = (A ^ data) & (A ^ temp) & 0x80; \
   c_flag = ((temp >> 8) & 1) ^ 1; \
   A = (uint8) temp; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SBX(cycles, read_func) \
{ \
   read_func(data); \
   temp = (A & X) - data; \
   c_flag = ((temp >> 8) & 1) ^ 1; \
   X = temp & 0xFF; \
   SET_NZ_FLAGS(X); \
   ADD_CYCLES(cycles); \
}

#define SEC() \
{ \
   c_flag = 1; \
   ADD_CYCLES(2); \
}

#define SED() \
{ \
   d_flag = 1; \
   ADD_CYCLES(2); \
}

#define SEI() \
{ \
   i_flag = 1; \
   ADD_CYCLES(2); \
}

/* undocumented */
#define SHA(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   data = A & X & ((uint8) ((addr >> 8) + 1)); \
   write_func(addr, data); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SHS(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   S = A & X; \
   data = S & ((uint8) ((addr >> 8) + 1)); \
   write_func(addr, data); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SHX(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   data = X & ((uint8) ((addr >> 8) + 1)); \
   write_func(addr, data); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SHY(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   data = Y & ((uint8) ((addr >> 8 ) + 1)); \
   write_func(addr, data); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SLO(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   c_flag = data >> 7; \
   data <<= 1; \
   write_func(addr, data); \
   A |= data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

/* undocumented */
#define SRE(cycles, read_func, write_func, addr) \
{ \
   read_func(addr, data); \
   c_flag = data & 1; \
   data >>= 1; \
   write_func(addr, data); \
   A ^= data; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(cycles); \
}

#define STA(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   write_func(addr, A); \
   ADD_CYCLES(cycles); \
}

#define STX(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   write_func(addr, X); \
   ADD_CYCLES(cycles); \
}

#define STY(cycles, read_func, write_func, addr) \
{ \
   read_func(addr); \
   write_func(addr, Y); \
   ADD_CYCLES(cycles); \
}

#define TAX() \
{ \
   X = A; \
   SET_NZ_FLAGS(X);\
   ADD_CYCLES(2); \
}

#define TAY() \
{ \
   Y = A; \
   SET_NZ_FLAGS(Y);\
   ADD_CYCLES(2); \
}

/* undocumented (triple-NOP) */
#define TOP() \
{ \
   PC += 2; \
   ADD_CYCLES(4); \
}

#define TSX() \
{ \
   X = S; \
   SET_NZ_FLAGS(X);\
   ADD_CYCLES(2); \
}

#define TXA() \
{ \
   A = X; \
   SET_NZ_FLAGS(A);\
   ADD_CYCLES(2); \
}

#define TXS() \
{ \
   S = X; \
   ADD_CYCLES(2); \
}

#define TYA() \
{ \
   A = Y; \
   SET_NZ_FLAGS(A); \
   ADD_CYCLES(2); \
}

#define DECLARE_LOCAL_REGS() \
   uint32 PC; \
   uint8 A, X, Y, S; \
   uint8 n_flag, v_flag, b_flag; \
   uint8 d_flag, i_flag, z_flag, c_flag;

#define GET_GLOBAL_REGS() \
{ \
   PC = cpu.pc_reg; \
   A = cpu.a_reg; \
   X = cpu.x_reg; \
   Y = cpu.y_reg; \
   SCATTER_FLAGS(cpu.p_reg); \
   S = cpu.s_reg; \
}

#define STORE_LOCAL_REGS() \
{ \
   cpu.pc_reg = PC; \
   cpu.a_reg = A; \
   cpu.x_reg = X; \
   cpu.y_reg = Y; \
   cpu.p_reg = COMBINE_FLAGS(); \
   cpu.s_reg = S; \
}

/*
** Zero-page helper macros
*/

#define ZP_READBYTE(addr)          (cpu.zp[(addr)])
#define ZP_WRITEBYTE(addr, value)  (cpu.zp[(addr)] = (uint8) (value))
#define ZP_READWORD(addr)          (PAGE_READWORD(cpu.zp, addr))

/*
** Memory-related macros
*/

#ifndef IS_BIG_ENDIAN
#define PAGE_READWORD(page, addr)  (*(uint16 *)((page) + (addr)))
#else
#define PAGE_READWORD(page, addr)  (page[(addr) + 1] << 8 | page[(addr)])
#endif

#define readword(a) mem_getword(a)
#define readbyte(a) mem_getbyte(a)

/*
** Middle man for faster albeit unsafe/inaccurate/unchecked memory access.
** Used only when address = PC, which is always a valid ROM access (in theory)
*/

#ifdef NES6502_FASTMEM

#define fast_readbyte(a) ({uint16 _a = (a); cpu.pages[_a >> MEM_PAGESHIFT][_a];})
#define fast_readword(a) ({uint16 _a = (a); ((_a & MEM_PAGEMASK) != MEM_PAGEMASK) ? PAGE_READWORD(cpu.pages[_a >> MEM_PAGESHIFT], _a) : mem_getword(_a);})
#define writebyte(a, v)  {uint16 _a = (a), _v = (v); if (_a < 0x2000) cpu.pages[0][_a & 0x7FF] = _v; else mem_putbyte(_a, _v);}

#else /* !NES6502_FASTMEM */

#define fast_readbyte(a) mem_getbyte(a)
#define fast_readword(a) mem_getword(a)
#define writebyte(a, v) mem_putbyte(a, v)

#endif /* !NES6502_FASTMEM */


#ifdef NES6502_DISASM
#define DISASSEMBLE MESSAGE_INFO(nes6502_disasm(PC, COMBINE_FLAGS(), A, X, Y, S));
#else
#define DISASSEMBLE
#endif


#ifdef NES6502_JUMPTABLE

#define OPCODE(xx, x...)  op##xx: x; OPCODE_NEXT
#define OPCODE_NEXT \
   if (remaining_cycles <= 0) break; \
   DISASSEMBLE; \
   goto *opcode_table[fast_readbyte(PC++)];

#else /* !NES6502_JUMPTABLE */

#define OPCODE(xx, x...)  case xx: x; break;
#define OPCODE_NEXT \
   DISASSEMBLE;  \
   switch (fast_readbyte(PC++))

#endif /* !NES6502_JUMPTABLE */

/* End of macros */


/* set the current context */
void nes6502_setcontext(const nes6502_t *src)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

/* get the current context */
void nes6502_getcontext(nes6502_t *context)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

/* get number of elapsed cycles */
uint32 nes6502_getcycles()
{
   return cpu.total_cycles;
}

/* Execute instructions until count expires
**
** Returns the number of cycles *actually* executed, which will be
** anywhere from zero to cycles + 6
*/
int nes6502_execute(int cycles)
{
   uint32 temp, addr; /* for macros */
   uint8 btemp, baddr; /* for macros */
   uint8 data;

   DECLARE_LOCAL_REGS();
   GET_GLOBAL_REGS();

#ifdef NES6502_JUMPTABLE

   static const void *opcode_table[256] =
   {
      &&op0x00, &&op0x01, &&op0x02, &&op0x03, &&op0x04, &&op0x05, &&op0x06, &&op0x07,
      &&op0x08, &&op0x09, &&op0x0A, &&op0x0B, &&op0x0C, &&op0x0D, &&op0x0E, &&op0x0F,
      &&op0x10, &&op0x11, &&op0x12, &&op0x13, &&op0x14, &&op0x15, &&op0x16, &&op0x17,
      &&op0x18, &&op0x19, &&op0x1A, &&op0x1B, &&op0x1C, &&op0x1D, &&op0x1E, &&op0x1F,
      &&op0x20, &&op0x21, &&op0x22, &&op0x23, &&op0x24, &&op0x25, &&op0x26, &&op0x27,
      &&op0x28, &&op0x29, &&op0x2A, &&op0x2B, &&op0x2C, &&op0x2D, &&op0x2E, &&op0x2F,
      &&op0x30, &&op0x31, &&op0x32, &&op0x33, &&op0x34, &&op0x35, &&op0x36, &&op0x37,
      &&op0x38, &&op0x39, &&op0x3A, &&op0x3B, &&op0x3C, &&op0x3D, &&op0x3E, &&op0x3F,
      &&op0x40, &&op0x41, &&op0x42, &&op0x43, &&op0x44, &&op0x45, &&op0x46, &&op0x47,
      &&op0x48, &&op0x49, &&op0x4A, &&op0x4B, &&op0x4C, &&op0x4D, &&op0x4E, &&op0x4F,
      &&op0x50, &&op0x51, &&op0x52, &&op0x53, &&op0x54, &&op0x55, &&op0x56, &&op0x57,
      &&op0x58, &&op0x59, &&op0x5A, &&op0x5B, &&op0x5C, &&op0x5D, &&op0x5E, &&op0x5F,
      &&op0x60, &&op0x61, &&op0x62, &&op0x63, &&op0x64, &&op0x65, &&op0x66, &&op0x67,
      &&op0x68, &&op0x69, &&op0x6A, &&op0x6B, &&op0x6C, &&op0x6D, &&op0x6E, &&op0x6F,
      &&op0x70, &&op0x71, &&op0x72, &&op0x73, &&op0x74, &&op0x75, &&op0x76, &&op0x77,
      &&op0x78, &&op0x79, &&op0x7A, &&op0x7B, &&op0x7C, &&op0x7D, &&op0x7E, &&op0x7F,
      &&op0x80, &&op0x81, &&op0x82, &&op0x83, &&op0x84, &&op0x85, &&op0x86, &&op0x87,
      &&op0x88, &&op0x89, &&op0x8A, &&op0x8B, &&op0x8C, &&op0x8D, &&op0x8E, &&op0x8F,
      &&op0x90, &&op0x91, &&op0x92, &&op0x93, &&op0x94, &&op0x95, &&op0x96, &&op0x97,
      &&op0x98, &&op0x99, &&op0x9A, &&op0x9B, &&op0x9C, &&op0x9D, &&op0x9E, &&op0x9F,
      &&op0xA0, &&op0xA1, &&op0xA2, &&op0xA3, &&op0xA4, &&op0xA5, &&op0xA6, &&op0xA7,
      &&op0xA8, &&op0xA9, &&op0xAA, &&op0xAB, &&op0xAC, &&op0xAD, &&op0xAE, &&op0xAF,
      &&op0xB0, &&op0xB1, &&op0xB2, &&op0xB3, &&op0xB4, &&op0xB5, &&op0xB6, &&op0xB7,
      &&op0xB8, &&op0xB9, &&op0xBA, &&op0xBB, &&op0xBC, &&op0xBD, &&op0xBE, &&op0xBF,
      &&op0xC0, &&op0xC1, &&op0xC2, &&op0xC3, &&op0xC4, &&op0xC5, &&op0xC6, &&op0xC7,
      &&op0xC8, &&op0xC9, &&op0xCA, &&op0xCB, &&op0xCC, &&op0xCD, &&op0xCE, &&op0xCF,
      &&op0xD0, &&op0xD1, &&op0xD2, &&op0xD3, &&op0xD4, &&op0xD5, &&op0xD6, &&op0xD7,
      &&op0xD8, &&op0xD9, &&op0xDA, &&op0xDB, &&op0xDC, &&op0xDD, &&op0xDE, &&op0xDF,
      &&op0xE0, &&op0xE1, &&op0xE2, &&op0xE3, &&op0xE4, &&op0xE5, &&op0xE6, &&op0xE7,
      &&op0xE8, &&op0xE9, &&op0xEA, &&op0xEB, &&op0xEC, &&op0xED, &&op0xEE, &&op0xEF,
      &&op0xF0, &&op0xF1, &&op0xF2, &&op0xF3, &&op0xF4, &&op0xF5, &&op0xF6, &&op0xF7,
      &&op0xF8, &&op0xF9, &&op0xFA, &&op0xFB, &&op0xFC, &&op0xFD, &&op0xFE, &&op0xFF
   };

#endif /* NES6502_JUMPTABLE */

   long remaining_cycles = cycles;

   /* check for DMA cycle burning */
   if (cpu.burn_cycles && remaining_cycles > 0)
   {
      int burn_for = MIN(remaining_cycles, cpu.burn_cycles);
      ADD_CYCLES(burn_for);
      cpu.burn_cycles -= burn_for;
   }

   PENDING_IRQ_PROC();

   /* Continue until we run out of cycles */
   while (remaining_cycles > 0)
   {
      /* Fetch and execute instruction */
      OPCODE_NEXT
      {
      OPCODE(0x00, BRK());                                          /* BRK */
      OPCODE(0x01, ORA(6, INDIR_X_BYTE));                           /* ORA ($nn,X) */
      OPCODE(0x02, JAM());                                          /* JAM */
      OPCODE(0x03, SLO(8, INDIR_X, writebyte, addr));               /* SLO ($nn,X) */
      OPCODE(0x04, DOP(3));                                         /* NOP $nn */
      OPCODE(0x05, ORA(3, ZERO_PAGE_BYTE));                         /* ORA $nn */
      OPCODE(0x06, ASL(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* ASL $nn */
      OPCODE(0x07, SLO(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* SLO $nn */
      OPCODE(0x08, PHP());                                          /* PHP */
      OPCODE(0x09, ORA(2, IMMEDIATE_BYTE));                         /* ORA #$nn */
      OPCODE(0x0A, ASL_A());                                        /* ASL A */
      OPCODE(0x0B, ANC(2, IMMEDIATE_BYTE));                         /* ANC #$nn */
      OPCODE(0x0C, TOP());                                          /* NOP $nnnn */
      OPCODE(0x0D, ORA(4, ABSOLUTE_BYTE));                          /* ORA $nnnn */
      OPCODE(0x0E, ASL(6, ABSOLUTE, writebyte, addr));              /* ASL $nnnn */
      OPCODE(0x0F, SLO(6, ABSOLUTE, writebyte, addr));              /* SLO $nnnn */

      OPCODE(0x10, BPL());                                          /* BPL $nnnn */
      OPCODE(0x11, ORA(5, INDIR_Y_BYTE_READ));                      /* ORA ($nn),Y */
      OPCODE(0x12, JAM());                                          /* JAM */
      OPCODE(0x13, SLO(8, INDIR_Y, writebyte, addr));               /* SLO ($nn),Y */
      OPCODE(0x14, DOP(4));                                         /* NOP $nn,X */
      OPCODE(0x15, ORA(4, ZP_IND_X_BYTE));                          /* ORA $nn,X */
      OPCODE(0x16, ASL(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* ASL $nn,X */
      OPCODE(0x17, SLO(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* SLO $nn,X */
      OPCODE(0x18, CLC());                                          /* CLC */
      OPCODE(0x19, ORA(4, ABS_IND_Y_BYTE_READ));                    /* ORA $nnnn,Y */
      OPCODE(0x1A, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0x1B, SLO(7, ABS_IND_Y, writebyte, addr));             /* SLO $nnnn,Y */
      OPCODE(0x1C, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0x1D, ORA(4, ABS_IND_X_BYTE_READ));                    /* ORA $nnnn,X */
      OPCODE(0x1E, ASL(7, ABS_IND_X, writebyte, addr));             /* ASL $nnnn,X */
      OPCODE(0x1F, SLO(7, ABS_IND_X, writebyte, addr));             /* SLO $nnnn,X */

      OPCODE(0x20, JSR());                                          /* JSR $nnnn */
      OPCODE(0x21, AND(6, INDIR_X_BYTE));                           /* AND ($nn,X) */
      OPCODE(0x22, JAM());                                          /* JAM */
      OPCODE(0x23, RLA(8, INDIR_X, writebyte, addr));               /* RLA ($nn,X) */
      OPCODE(0x24, NES_CPU_BIT(3, ZERO_PAGE_BYTE));                         /* BIT $nn */
      OPCODE(0x25, AND(3, ZERO_PAGE_BYTE));                         /* AND $nn */
      OPCODE(0x26, ROL(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* ROL $nn */
      OPCODE(0x27, RLA(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* RLA $nn */
      OPCODE(0x28, PLP());                                          /* PLP */
      OPCODE(0x29, AND(2, IMMEDIATE_BYTE));                         /* AND #$nn */
      OPCODE(0x2A, ROL_A());                                        /* ROL A */
      OPCODE(0x2B, ANC(2, IMMEDIATE_BYTE));                         /* ANC #$nn */
      OPCODE(0x2C, NES_CPU_BIT(4, ABSOLUTE_BYTE));                          /* BIT $nnnn */
      OPCODE(0x2D, AND(4, ABSOLUTE_BYTE));                          /* AND $nnnn */
      OPCODE(0x2E, ROL(6, ABSOLUTE, writebyte, addr));              /* ROL $nnnn */
      OPCODE(0x2F, RLA(6, ABSOLUTE, writebyte, addr));              /* RLA $nnnn */

      OPCODE(0x30, BMI());                                          /* BMI $nnnn */
      OPCODE(0x31, AND(5, INDIR_Y_BYTE_READ));                      /* AND ($nn),Y */
      OPCODE(0x32, JAM());                                          /* JAM */
      OPCODE(0x33, RLA(8, INDIR_Y, writebyte, addr));               /* RLA ($nn),Y */
      OPCODE(0x34, DOP(4));                                         /* NOP */
      OPCODE(0x35, AND(4, ZP_IND_X_BYTE));                          /* AND $nn,X */
      OPCODE(0x36, ROL(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* ROL $nn,X */
      OPCODE(0x37, RLA(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* RLA $nn,X */
      OPCODE(0x38, SEC());                                          /* SEC */
      OPCODE(0x39, AND(4, ABS_IND_Y_BYTE_READ));                    /* AND $nnnn,Y */
      OPCODE(0x3A, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0x3B, RLA(7, ABS_IND_Y, writebyte, addr));             /* RLA $nnnn,Y */
      OPCODE(0x3C, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0x3D, AND(4, ABS_IND_X_BYTE_READ));                    /* AND $nnnn,X */
      OPCODE(0x3E, ROL(7, ABS_IND_X, writebyte, addr));             /* ROL $nnnn,X */
      OPCODE(0x3F, RLA(7, ABS_IND_X, writebyte, addr));             /* RLA $nnnn,X */

      OPCODE(0x40, RTI());                                          /* RTI */
      OPCODE(0x41, EOR(6, INDIR_X_BYTE));                           /* EOR ($nn,X) */
      OPCODE(0x42, JAM());                                          /* JAM */
      OPCODE(0x43, SRE(8, INDIR_X, writebyte, addr));               /* SRE ($nn,X) */
      OPCODE(0x44, DOP(3));                                         /* NOP $nn */
      OPCODE(0x45, EOR(3, ZERO_PAGE_BYTE));                         /* EOR $nn */
      OPCODE(0x46, LSR(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* LSR $nn */
      OPCODE(0x47, SRE(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* SRE $nn */
      OPCODE(0x48, PHA());                                          /* PHA */
      OPCODE(0x49, EOR(2, IMMEDIATE_BYTE));                         /* EOR #$nn */
      OPCODE(0x4A, LSR_A());                                        /* LSR A */
      OPCODE(0x4B, ASR(2, IMMEDIATE_BYTE));                         /* ASR #$nn */
      OPCODE(0x4C, JMP_ABSOLUTE());                                 /* JMP $nnnn */
      OPCODE(0x4D, EOR(4, ABSOLUTE_BYTE));                          /* EOR $nnnn */
      OPCODE(0x4E, LSR(6, ABSOLUTE, writebyte, addr));              /* LSR $nnnn */
      OPCODE(0x4F, SRE(6, ABSOLUTE, writebyte, addr));              /* SRE $nnnn */

      OPCODE(0x50, BVC());                                          /* BVC $nnnn */
      OPCODE(0x51, EOR(5, INDIR_Y_BYTE_READ));                      /* EOR ($nn),Y */
      OPCODE(0x52, JAM());                                          /* JAM */
      OPCODE(0x53, SRE(8, INDIR_Y, writebyte, addr));               /* SRE ($nn),Y */
      OPCODE(0x54, DOP(4));                                         /* NOP $nn,X */
      OPCODE(0x55, EOR(4, ZP_IND_X_BYTE));                          /* EOR $nn,X */
      OPCODE(0x56, LSR(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* LSR $nn,X */
      OPCODE(0x57, SRE(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* SRE $nn,X */
      OPCODE(0x58, CLI());                                          /* CLI */
      OPCODE(0x59, EOR(4, ABS_IND_Y_BYTE_READ));                    /* EOR $nnnn,Y */
      OPCODE(0x5A, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0x5B, SRE(7, ABS_IND_Y, writebyte, addr));             /* SRE $nnnn,Y */
      OPCODE(0x5C, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0x5D, EOR(4, ABS_IND_X_BYTE_READ));                    /* EOR $nnnn,X */
      OPCODE(0x5E, LSR(7, ABS_IND_X, writebyte, addr));             /* LSR $nnnn,X */
      OPCODE(0x5F, SRE(7, ABS_IND_X, writebyte, addr));             /* SRE $nnnn,X */

      OPCODE(0x60, RTS());                                          /* RTS */
      OPCODE(0x61, ADC(6, INDIR_X_BYTE));                           /* ADC ($nn,X) */
      OPCODE(0x62, JAM());                                          /* JAM */
      OPCODE(0x63, RRA(8, INDIR_X, writebyte, addr));               /* RRA ($nn,X) */
      OPCODE(0x64, DOP(3));                                         /* NOP $nn */
      OPCODE(0x65, ADC(3, ZERO_PAGE_BYTE));                         /* ADC $nn */
      OPCODE(0x66, ROR(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* ROR $nn */
      OPCODE(0x67, RRA(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* RRA $nn */
      OPCODE(0x68, PLA());                                          /* PLA */
      OPCODE(0x69, ADC(2, IMMEDIATE_BYTE));                         /* ADC #$nn */
      OPCODE(0x6A, ROR_A());                                        /* ROR A */
      OPCODE(0x6B, ARR(2, IMMEDIATE_BYTE));                         /* ARR #$nn */
      OPCODE(0x6C, JMP_INDIRECT());                                 /* JMP ($nnnn) */
      OPCODE(0x6D, ADC(4, ABSOLUTE_BYTE));                          /* ADC $nnnn */
      OPCODE(0x6E, ROR(6, ABSOLUTE, writebyte, addr));              /* ROR $nnnn */
      OPCODE(0x6F, RRA(6, ABSOLUTE, writebyte, addr));              /* RRA $nnnn */

      OPCODE(0x70, BVS());                                          /* BVS $nnnn */
      OPCODE(0x71, ADC(5, INDIR_Y_BYTE_READ));                      /* ADC ($nn),Y */
      OPCODE(0x72, JAM());                                          /* JAM */
      OPCODE(0x73, RRA(8, INDIR_Y, writebyte, addr));               /* RRA ($nn),Y */
      OPCODE(0x74, DOP(4));                                         /* NOP $nn,X */
      OPCODE(0x75, ADC(4, ZP_IND_X_BYTE));                          /* ADC $nn,X */
      OPCODE(0x76, ROR(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* ROR $nn,X */
      OPCODE(0x77, RRA(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* RRA $nn,X */
      OPCODE(0x78, SEI());                                          /* SEI */
      OPCODE(0x79, ADC(4, ABS_IND_Y_BYTE_READ));                    /* ADC $nnnn,Y */
      OPCODE(0x7A, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0x7B, RRA(7, ABS_IND_Y, writebyte, addr));             /* RRA $nnnn,Y */
      OPCODE(0x7C, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0x7D, ADC(4, ABS_IND_X_BYTE_READ));                    /* ADC $nnnn,X */
      OPCODE(0x7E, ROR(7, ABS_IND_X, writebyte, addr));             /* ROR $nnnn,X */
      OPCODE(0x7F, RRA(7, ABS_IND_X, writebyte, addr));             /* RRA $nnnn,X */

      OPCODE(0x80, DOP(2));                                         /* NOP #$nn */
      OPCODE(0x81, STA(6, INDIR_X_ADDR, writebyte, addr));          /* STA ($nn,X) */
      OPCODE(0x82, DOP(2));                                         /* NOP #$nn */
      OPCODE(0x83, SAX(6, INDIR_X_ADDR, writebyte, addr));          /* SAX ($nn,X) */
      OPCODE(0x84, STY(3, ZERO_PAGE_ADDR, ZP_WRITEBYTE, baddr));    /* STY $nn */
      OPCODE(0x85, STA(3, ZERO_PAGE_ADDR, ZP_WRITEBYTE, baddr));    /* STA $nn */
      OPCODE(0x86, STX(3, ZERO_PAGE_ADDR, ZP_WRITEBYTE, baddr));    /* STX $nn */
      OPCODE(0x87, SAX(3, ZERO_PAGE_ADDR, ZP_WRITEBYTE, baddr));    /* SAX $nn */
      OPCODE(0x88, DEY());                                          /* DEY */
      OPCODE(0x89, DOP(2));                                         /* NOP #$nn */
      OPCODE(0x8A, TXA());                                          /* TXA */
      OPCODE(0x8B, ANE(2, IMMEDIATE_BYTE));                         /* ANE #$nn */
      OPCODE(0x8C, STY(4, ABSOLUTE_ADDR, writebyte, addr));         /* STY $nnnn */
      OPCODE(0x8D, STA(4, ABSOLUTE_ADDR, writebyte, addr));         /* STA $nnnn */
      OPCODE(0x8E, STX(4, ABSOLUTE_ADDR, writebyte, addr));         /* STX $nnnn */
      OPCODE(0x8F, SAX(4, ABSOLUTE_ADDR, writebyte, addr));         /* SAX $nnnn */

      OPCODE(0x90, BCC());                                          /* BCC $nnnn */
      OPCODE(0x91, STA(6, INDIR_Y_ADDR, writebyte, addr));          /* STA ($nn),Y */
      OPCODE(0x92, JAM());                                          /* JAM */
      OPCODE(0x93, SHA(6, INDIR_Y_ADDR, writebyte, addr));          /* SHA ($nn),Y */
      OPCODE(0x94, STY(4, ZP_IND_X_ADDR, ZP_WRITEBYTE, baddr));     /* STY $nn,X */
      OPCODE(0x95, STA(4, ZP_IND_X_ADDR, ZP_WRITEBYTE, baddr));     /* STA $nn,X */
      OPCODE(0x96, STX(4, ZP_IND_Y_ADDR, ZP_WRITEBYTE, baddr));     /* STX $nn,Y */
      OPCODE(0x97, SAX(4, ZP_IND_Y_ADDR, ZP_WRITEBYTE, baddr));     /* SAX $nn,Y */
      OPCODE(0x98, TYA());                                          /* TYA */
      OPCODE(0x99, STA(5, ABS_IND_Y_ADDR, writebyte, addr));        /* STA $nnnn,Y */
      OPCODE(0x9A, TXS());                                          /* TXS */
      OPCODE(0x9B, SHS(5, ABS_IND_Y_ADDR, writebyte, addr));        /* SHS $nnnn,Y */
      OPCODE(0x9C, SHY(5, ABS_IND_X_ADDR, writebyte, addr));        /* SHY $nnnn,X */
      OPCODE(0x9D, STA(5, ABS_IND_X_ADDR, writebyte, addr));        /* STA $nnnn,X */
      OPCODE(0x9E, SHX(5, ABS_IND_Y_ADDR, writebyte, addr));        /* SHX $nnnn,Y */
      OPCODE(0x9F, SHA(5, ABS_IND_Y_ADDR, writebyte, addr));        /* SHA $nnnn,Y */

      OPCODE(0xA0, LDY(2, IMMEDIATE_BYTE));                         /* LDY #$nn */
      OPCODE(0xA1, LDA(6, INDIR_X_BYTE));                           /* LDA ($nn,X) */
      OPCODE(0xA2, LDX(2, IMMEDIATE_BYTE));                         /* LDX #$nn */
      OPCODE(0xA3, LAX(6, INDIR_X_BYTE));                           /* LAX ($nn,X) */
      OPCODE(0xA4, LDY(3, ZERO_PAGE_BYTE));                         /* LDY $nn */
      OPCODE(0xA5, LDA(3, ZERO_PAGE_BYTE));                         /* LDA $nn */
      OPCODE(0xA6, LDX(3, ZERO_PAGE_BYTE));                         /* LDX $nn */
      OPCODE(0xA7, LAX(3, ZERO_PAGE_BYTE));                         /* LAX $nn */
      OPCODE(0xA8, TAY());                                          /* TAY */
      OPCODE(0xA9, LDA(2, IMMEDIATE_BYTE));                         /* LDA #$nn */
      OPCODE(0xAA, TAX());                                          /* TAX */
      OPCODE(0xAB, LXA(2, IMMEDIATE_BYTE));                         /* LXA #$nn */
      OPCODE(0xAC, LDY(4, ABSOLUTE_BYTE));                          /* LDY $nnnn */
      OPCODE(0xAD, LDA(4, ABSOLUTE_BYTE));                          /* LDA $nnnn */
      OPCODE(0xAE, LDX(4, ABSOLUTE_BYTE));                          /* LDX $nnnn */
      OPCODE(0xAF, LAX(4, ABSOLUTE_BYTE));                          /* LAX $nnnn */

      OPCODE(0xB0, BCS());                                          /* BCS $nnnn */
      OPCODE(0xB1, LDA(5, INDIR_Y_BYTE_READ));                      /* LDA ($nn),Y */
      OPCODE(0xB2, JAM());                                          /* JAM */
      OPCODE(0xB3, LAX(5, INDIR_Y_BYTE_READ));                      /* LAX ($nn),Y */
      OPCODE(0xB4, LDY(4, ZP_IND_X_BYTE));                          /* LDY $nn,X */
      OPCODE(0xB5, LDA(4, ZP_IND_X_BYTE));                          /* LDA $nn,X */
      OPCODE(0xB6, LDX(4, ZP_IND_Y_BYTE));                          /* LDX $nn,Y */
      OPCODE(0xB7, LAX(4, ZP_IND_Y_BYTE));                          /* LAX $nn,Y */
      OPCODE(0xB8, CLV());                                          /* CLV */
      OPCODE(0xB9, LDA(4, ABS_IND_Y_BYTE_READ));                    /* LDA $nnnn,Y */
      OPCODE(0xBA, TSX());                                          /* TSX */
      OPCODE(0xBB, LAS(4, ABS_IND_Y_BYTE_READ));                    /* LAS $nnnn,Y */
      OPCODE(0xBC, LDY(4, ABS_IND_X_BYTE_READ));                    /* LDY $nnnn,X */
      OPCODE(0xBD, LDA(4, ABS_IND_X_BYTE_READ));                    /* LDA $nnnn,X */
      OPCODE(0xBE, LDX(4, ABS_IND_Y_BYTE_READ));                    /* LDX $nnnn,Y */
      OPCODE(0xBF, LAX(4, ABS_IND_Y_BYTE_READ));                    /* LAX $nnnn,Y */

      OPCODE(0xC0, CPY(2, IMMEDIATE_BYTE));                         /* CPY #$nn */
      OPCODE(0xC1, CMP(6, INDIR_X_BYTE));                           /* CMP ($nn,X) */
      OPCODE(0xC2, DOP(2));                                         /* NOP #$nn */
      OPCODE(0xC3, DCP(8, INDIR_X, writebyte, addr));               /* DCP ($nn,X) */
      OPCODE(0xC4, CPY(3, ZERO_PAGE_BYTE));                         /* CPY $nn */
      OPCODE(0xC5, CMP(3, ZERO_PAGE_BYTE));                         /* CMP $nn */
      OPCODE(0xC6, NES_CPU_DEC(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* DEC $nn */
      OPCODE(0xC7, DCP(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* DCP $nn */
      OPCODE(0xC8, INY());                                          /* INY */
      OPCODE(0xC9, CMP(2, IMMEDIATE_BYTE));                         /* CMP #$nn */
      OPCODE(0xCA, DEX());                                          /* DEX */
      OPCODE(0xCB, SBX(2, IMMEDIATE_BYTE));                         /* SBX #$nn */
      OPCODE(0xCC, CPY(4, ABSOLUTE_BYTE));                          /* CPY $nnnn */
      OPCODE(0xCD, CMP(4, ABSOLUTE_BYTE));                          /* CMP $nnnn */
      OPCODE(0xCE, NES_CPU_DEC(6, ABSOLUTE, writebyte, addr));              /* DEC $nnnn */
      OPCODE(0xCF, DCP(6, ABSOLUTE, writebyte, addr));              /* DCP $nnnn */

      OPCODE(0xD0, BNE());                                          /* BNE $nnnn */
      OPCODE(0xD1, CMP(5, INDIR_Y_BYTE_READ));                      /* CMP ($nn),Y */
      OPCODE(0xD2, JAM());                                          /* JAM */
      OPCODE(0xD3, DCP(8, INDIR_Y, writebyte, addr));               /* DCP ($nn),Y */
      OPCODE(0xD4, DOP(4));                                         /* NOP $nn,X */
      OPCODE(0xD5, CMP(4, ZP_IND_X_BYTE));                          /* CMP $nn,X */
      OPCODE(0xD6, NES_CPU_DEC(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* DEC $nn,X */
      OPCODE(0xD7, DCP(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* DCP $nn,X */
      OPCODE(0xD8, CLD());                                          /* CLD */
      OPCODE(0xD9, CMP(4, ABS_IND_Y_BYTE_READ));                    /* CMP $nnnn,Y */
      OPCODE(0xDA, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0xDB, DCP(7, ABS_IND_Y, writebyte, addr));             /* DCP $nnnn,Y */
      OPCODE(0xDC, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0xDD, CMP(4, ABS_IND_X_BYTE_READ));                    /* CMP $nnnn,X */
      OPCODE(0xDE, NES_CPU_DEC(7, ABS_IND_X, writebyte, addr));             /* DEC $nnnn,X */
      OPCODE(0xDF, DCP(7, ABS_IND_X, writebyte, addr));             /* DCP $nnnn,X */

      OPCODE(0xE0, CPX(2, IMMEDIATE_BYTE));                         /* CPX #$nn */
      OPCODE(0xE1, SBC(6, INDIR_X_BYTE));                           /* SBC ($nn,X) */
      OPCODE(0xE2, DOP(2));                                         /* NOP #$nn */
      OPCODE(0xE3, ISB(8, INDIR_X, writebyte, addr));               /* ISB ($nn,X) */
      OPCODE(0xE4, CPX(3, ZERO_PAGE_BYTE));                         /* CPX $nn */
      OPCODE(0xE5, SBC(3, ZERO_PAGE_BYTE));                         /* SBC $nn */
      OPCODE(0xE6, INC(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* INC $nn */
      OPCODE(0xE7, ISB(5, ZERO_PAGE, ZP_WRITEBYTE, baddr));         /* ISB $nn */
      OPCODE(0xE8, INX());                                          /* INX */
      OPCODE(0xE9, SBC(2, IMMEDIATE_BYTE));                         /* SBC #$nn */
      OPCODE(0xEA, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0xEB, SBC(2, IMMEDIATE_BYTE));                         /* USBC #$nn */
      OPCODE(0xEC, CPX(4, ABSOLUTE_BYTE));                          /* CPX $nnnn */
      OPCODE(0xED, SBC(4, ABSOLUTE_BYTE));                          /* SBC $nnnn */
      OPCODE(0xEE, INC(6, ABSOLUTE, writebyte, addr));              /* INC $nnnn */
      OPCODE(0xEF, ISB(6, ABSOLUTE, writebyte, addr));              /* ISB $nnnn */

      OPCODE(0xF0, BEQ());                                          /* BEQ $nnnn */
      OPCODE(0xF1, SBC(5, INDIR_Y_BYTE_READ));                      /* SBC ($nn),Y */
      OPCODE(0xF2, JAM());                                          /* JAM */
      OPCODE(0xF3, ISB(8, INDIR_Y, writebyte, addr));               /* ISB ($nn),Y */
      OPCODE(0xF4, DOP(4));                                         /* NOP ($nn,X) */
      OPCODE(0xF5, SBC(4, ZP_IND_X_BYTE));                          /* SBC $nn,X */
      OPCODE(0xF6, INC(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* INC $nn,X */
      OPCODE(0xF7, ISB(6, ZP_IND_X, ZP_WRITEBYTE, baddr));          /* ISB $nn,X */
      OPCODE(0xF8, SED());                                          /* SED */
      OPCODE(0xF9, SBC(4, ABS_IND_Y_BYTE_READ));                    /* SBC $nnnn,Y */
      OPCODE(0xFA, NES_CPU_NOP());                                          /* NOP */
      OPCODE(0xFB, ISB(7, ABS_IND_Y, writebyte, addr));             /* ISB $nnnn,Y */
      OPCODE(0xFC, TOP());                                          /* NOP $nnnn,X */
      OPCODE(0xFD, SBC(4, ABS_IND_X_BYTE_READ));                    /* SBC $nnnn,X */
      OPCODE(0xFE, INC(7, ABS_IND_X, writebyte, addr));             /* INC $nnnn,X */
      OPCODE(0xFF, ISB(7, ABS_IND_X, writebyte, addr));             /* ISB $nnnn,X */
      }
   }

   /* store local copy of regs */
   STORE_LOCAL_REGS();

   /* Return our actual amount of executed cycles */
   cycles -= remaining_cycles; // remaining_cycles can be negative, which is fine
   cpu.total_cycles += cycles;

   return cycles;
}

/* Non-maskable interrupt */
void nes6502_nmi(void)
{
   if (cpu.jammed)
      return;

   DECLARE_LOCAL_REGS();
   GET_GLOBAL_REGS();
   NMI_PROC();
   STORE_LOCAL_REGS();
   cpu.burn_cycles += INT_CYCLES;
}

/* Interrupt request */
void nes6502_irq(void)
{
   if (cpu.jammed)
      return;

   if (cpu.p_reg & I_FLAG)
   {
      cpu.int_pending = 1;
   }
   else
   {
      DECLARE_LOCAL_REGS();
      GET_GLOBAL_REGS();
      IRQ_PROC();
      STORE_LOCAL_REGS();
      cpu.burn_cycles += INT_CYCLES;
   }
}

void nes6502_irq_clear(void)
{
   cpu.p_reg &= I_FLAG;
}

/* Set dead cycle period */
void nes6502_burn(int cycles)
{
   cpu.burn_cycles += cycles;
}

/* Issue a CPU Reset */
void nes6502_reset(void)
{
   cpu.zp    = cpu.pages[0] + 0x000; // Page 0
   cpu.stack = cpu.pages[0] + 0x100; // Page 1
   cpu.p_reg = Z_FLAG | R_FLAG | I_FLAG;  /* Reserved bit always 1 */
   cpu.pc_reg = readword(RESET_VECTOR);   /* Fetch reset vector */
   cpu.int_pending = false;               /* No pending interrupts */
   cpu.jammed = false;
   cpu.burn_cycles = RESET_CYCLES;
}

/* Create a nes6502 object */
nes6502_t *nes6502_init(uint8 **memmap)
{
   memset(&cpu, 0, sizeof(nes6502_t));
   cpu.pages = memmap;

   return &cpu;
}

/* Destroy a nes6502 object */
void nes6502_shutdown(void)
{
   //
}


// Nofrendo: dis.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/dis.c: 6502 disassembler based on code from John Saeger
**
*/



#ifdef NES6502_DISASM

/* addressing modes */
enum
{
   _imp,
   _acc,
   _rel,
   _imm,
   _abs,
   _abs_x,
   _abs_y,
   _zero,
   _zero_x,
   _zero_y,
   _ind,
   _ind_x,
   _ind_y
};

/* keep a filthy local copy of PC to
** reduce the amount of parameter passing
*/
static uint32 pc_reg;

/* if we ever overrun this buffer, something will
** have gone very wrong anyway...
*/
static char disasm_buf[256];


static uint8 dis_op8(void)
{
   return (mem_getbyte(pc_reg + 1));
}

static uint16 dis_op16(void)
{
   return (mem_getbyte(pc_reg + 1) + (mem_getbyte(pc_reg + 2) << 8));
}

static int dis_show_ind(char *buf)
{
   return sprintf(buf, "(%04X)  ", dis_op16());
}

static int dis_show_ind_x(char *buf)
{
   return sprintf(buf, "(%02X,x)  ", dis_op8());
}

static int dis_show_ind_y(char *buf)
{
   return sprintf(buf, "(%02X),y  ", dis_op8());
}

static int dis_show_zero_x(char *buf)
{
   return sprintf(buf, " %02X,x   ", dis_op8());
}

static int dis_show_zero_y(char *buf)
{
   return sprintf(buf, " %02X,y   ", dis_op8());
}

static int dis_show_abs_y(char *buf)
{
   return sprintf(buf, " %04X,y ", dis_op16());
}

static int dis_show_abs_x(char *buf)
{
   return sprintf(buf, " %04X,x ", dis_op16());
}

static int dis_show_zero(char *buf)
{
   return sprintf(buf, " %02X     ", dis_op8());
}

static int dis_show_abs(char *buf)
{
   return sprintf(buf, " %04X   ", dis_op16());
}

static int dis_show_immediate(char *buf)
{
   return sprintf(buf, "#%02X     ", dis_op8());
}

static int dis_show_acc(char *buf)
{
   return sprintf(buf, " a      ");
}

static int dis_show_relative(char *buf)
{
   int target;

   target = (int8) dis_op8();
   target += (pc_reg + 2);
   return sprintf(buf, " %04X   ", target);
}

static int dis_show_code(char *buf, int optype)
{
   char *dest = buf + sprintf(buf, "%02X ", mem_getbyte(pc_reg));

   switch (optype)
   {
   case _imp:
   case _acc:
      dest += sprintf(dest, "      ");
      break;

   case _rel:
   case _imm:
   case _zero:
   case _zero_x:
   case _zero_y:
   case _ind_y:
   case _ind_x:
      dest += sprintf(dest, "%02X    ", mem_getbyte(pc_reg + 1));
      break;

   case _abs:
   case _abs_x:
   case _abs_y:
   case _ind:
      dest += sprintf(dest, "%02X %02X ", mem_getbyte(pc_reg + 1), mem_getbyte(pc_reg + 2));
      break;
   }

   return (int) (dest - buf);
}

static int dis_show_op(char *buf, char *opstr, int optype)
{
   char *dest = buf;

   dest += dis_show_code(dest, optype);
   dest += sprintf(dest, "%s ", opstr);

   switch(optype)
   {
   case _imp:     dest += sprintf(dest, "        ");  break;
   case _acc:     dest += dis_show_acc(dest);         break;
   case _rel:     dest += dis_show_relative(dest);    break;
   case _imm:     dest += dis_show_immediate(dest);   break;
   case _abs:     dest += dis_show_abs(dest);         break;
   case _abs_x:   dest += dis_show_abs_x(dest);       break;
   case _abs_y:   dest += dis_show_abs_y(dest);       break;
   case _zero:    dest += dis_show_zero(dest);        break;
   case _zero_x:  dest += dis_show_zero_x(dest);      break;
   case _zero_y:  dest += dis_show_zero_y(dest);      break;
   case _ind:     dest += dis_show_ind(dest);         break;
   case _ind_x:   dest += dis_show_ind_x(dest);       break;
   case _ind_y:   dest += dis_show_ind_y(dest);       break;
   }

   return (int) (dest - buf);
}

char *nes6502_disasm(uint32 PC, uint8 P, uint8 A, uint8 X, uint8 Y, uint8 S)
{
   char *buf = disasm_buf;
   char *op;
   int type;

   pc_reg = PC;

   buf += sprintf(buf, "%04X: ", pc_reg);

   switch (mem_getbyte(pc_reg))
   {
   case 0x00: op = "brk"; type = _imp;    break;
   case 0x01: op = "ora"; type = _ind_x;  break;
   case 0x02: op = "jam"; type = _imp;    break;
   case 0x03: op = "slo"; type = _ind_x;  break;
   case 0x04: op = "nop"; type = _zero;   break;
   case 0x05: op = "ora"; type = _zero;   break;
   case 0x06: op = "asl"; type = _zero;   break;
   case 0x07: op = "slo"; type = _zero;   break;
   case 0x08: op = "php"; type = _imp;    break;
   case 0x09: op = "ora"; type = _imm;    break;
   case 0x0a: op = "asl"; type = _acc;    break;
   case 0x0b: op = "anc"; type = _imm;    break;
   case 0x0c: op = "nop"; type = _abs;    break;
   case 0x0d: op = "ora"; type = _abs;    break;
   case 0x0e: op = "asl"; type = _abs;    break;
   case 0x0f: op = "slo"; type = _abs;    break;

   case 0x10: op = "bpl"; type = _rel;    break;
   case 0x11: op = "ora"; type = _ind_y;  break;
   case 0x12: op = "jam"; type = _imp;    break;
   case 0x13: op = "slo"; type = _ind_y;  break;
   case 0x14: op = "nop"; type = _zero_x; break;
   case 0x15: op = "ora"; type = _zero_x; break;
   case 0x16: op = "asl"; type = _zero_x; break;
   case 0x17: op = "slo"; type = _zero_x; break;
   case 0x18: op = "clc"; type = _imp;    break;
   case 0x19: op = "ora"; type = _abs_y;  break;
   case 0x1a: op = "nop"; type = _imp;    break;
   case 0x1b: op = "slo"; type = _abs_y;  break;
   case 0x1c: op = "nop"; type = _abs_x;  break;
   case 0x1d: op = "ora"; type = _abs_x;  break;
   case 0x1e: op = "asl"; type = _abs_x;  break;
   case 0x1f: op = "slo"; type = _abs_x;  break;

   case 0x20: op = "jsr"; type = _abs;    break;
   case 0x21: op = "and"; type = _ind_x;  break;
   case 0x22: op = "jam"; type = _imp;    break;
   case 0x23: op = "rla"; type = _ind_x;  break;
   case 0x24: op = "bit"; type = _zero;   break;
   case 0x25: op = "and"; type = _zero;   break;
   case 0x26: op = "rol"; type = _zero;   break;
   case 0x27: op = "rla"; type = _zero;   break;
   case 0x28: op = "plp"; type = _imp;    break;
   case 0x29: op = "and"; type = _imm;    break;
   case 0x2a: op = "rol"; type = _acc;    break;
   case 0x2b: op = "anc"; type = _imm;    break;
   case 0x2c: op = "bit"; type = _abs;    break;
   case 0x2d: op = "and"; type = _abs;    break;
   case 0x2e: op = "rol"; type = _abs;    break;
   case 0x2f: op = "rla"; type = _abs;    break;

   case 0x30: op = "bmi"; type = _rel;    break;
   case 0x31: op = "and"; type = _ind_y;  break;
   case 0x32: op = "jam"; type = _imp;    break;
   case 0x33: op = "rla"; type = _ind_y;  break;
   case 0x34: op = "nop"; type = _imp;    break;
   case 0x35: op = "and"; type = _zero_x; break;
   case 0x36: op = "rol"; type = _zero_x; break;
   case 0x37: op = "rla"; type = _zero_x; break;
   case 0x38: op = "sec"; type = _imp;    break;
   case 0x39: op = "and"; type = _abs_y;  break;
   case 0x3a: op = "nop"; type = _imp;    break;
   case 0x3b: op = "rla"; type = _abs_y;  break;
   case 0x3c: op = "nop"; type = _abs_x;  break;
   case 0x3d: op = "and"; type = _abs_x;  break;
   case 0x3e: op = "rol"; type = _abs_x;  break;
   case 0x3f: op = "rla"; type = _abs_x;  break;

   case 0x40: op = "rti"; type = _imp;    break;
   case 0x41: op = "eor"; type = _ind_x;  break;
   case 0x42: op = "jam"; type = _imp;    break;
   case 0x43: op = "sre"; type = _ind_x;  break;
   case 0x44: op = "nop"; type = _zero;   break;
   case 0x45: op = "eor"; type = _zero;   break;
   case 0x46: op = "lsr"; type = _zero;   break;
   case 0x47: op = "sre"; type = _zero;   break;
   case 0x48: op = "pha"; type = _imp;    break;
   case 0x49: op = "eor"; type = _imm;    break;
   case 0x4a: op = "lsr"; type = _acc;    break;
   case 0x4b: op = "asr"; type = _imm;    break;
   case 0x4c: op = "jmp"; type = _abs;    break;
   case 0x4d: op = "eor"; type = _abs;    break;
   case 0x4e: op = "lsr"; type = _abs;    break;
   case 0x4f: op = "sre"; type = _abs;    break;

   case 0x50: op = "bvc"; type = _rel;    break;
   case 0x51: op = "eor"; type = _ind_y;  break;
   case 0x52: op = "jam"; type = _imp;    break;
   case 0x53: op = "sre"; type = _ind_y;  break;
   case 0x54: op = "nop"; type = _zero_x; break;
   case 0x55: op = "eor"; type = _zero_x; break;
   case 0x56: op = "lsr"; type = _zero_x; break;
   case 0x57: op = "sre"; type = _zero_x; break;
   case 0x58: op = "cli"; type = _imp;    break;
   case 0x59: op = "eor"; type = _abs_y;  break;
   case 0x5a: op = "nop"; type = _imp;    break;
   case 0x5b: op = "sre"; type = _abs_y;  break;
   case 0x5c: op = "nop"; type = _abs_x;  break;
   case 0x5d: op = "eor"; type = _abs_x;  break;
   case 0x5e: op = "lsr"; type = _abs_x;  break;
   case 0x5f: op = "sre"; type = _abs_x;  break;

   case 0x60: op = "rts"; type = _imp;    break;
   case 0x61: op = "adc"; type = _ind_x;  break;
   case 0x62: op = "jam"; type = _imp;    break;
   case 0x63: op = "rra"; type = _ind_x;  break;
   case 0x64: op = "nop"; type = _zero;   break;
   case 0x65: op = "adc"; type = _zero;   break;
   case 0x66: op = "ror"; type = _zero;   break;
   case 0x67: op = "rra"; type = _zero;   break;
   case 0x68: op = "pla"; type = _imp;    break;
   case 0x69: op = "adc"; type = _imm;    break;
   case 0x6a: op = "ror"; type = _acc;    break;
   case 0x6b: op = "arr"; type = _imm;    break;
   case 0x6c: op = "jmp"; type = _ind;    break;
   case 0x6d: op = "adc"; type = _abs;    break;
   case 0x6e: op = "ror"; type = _abs;    break;
   case 0x6f: op = "rra"; type = _abs;    break;

   case 0x70: op = "bvs"; type = _rel;    break;
   case 0x71: op = "adc"; type = _ind_y;  break;
   case 0x72: op = "jam"; type = _imp;    break;
   case 0x73: op = "rra"; type = _ind_y;  break;
   case 0x74: op = "nop"; type = _zero_x; break;
   case 0x75: op = "adc"; type = _zero_x; break;
   case 0x76: op = "ror"; type = _zero_x; break;
   case 0x77: op = "rra"; type = _zero_x; break;
   case 0x78: op = "sei"; type = _imp;    break;
   case 0x79: op = "adc"; type = _abs_y;  break;
   case 0x7a: op = "nop"; type = _imp;    break;
   case 0x7b: op = "rra"; type = _abs_y;  break;
   case 0x7c: op = "nop"; type = _abs_x;  break;
   case 0x7d: op = "adc"; type = _abs_x;  break;
   case 0x7e: op = "ror"; type = _abs_x;  break;
   case 0x7f: op = "rra"; type = _abs_x;  break;

   case 0x80: op = "nop"; type = _imm;    break;
   case 0x81: op = "sta"; type = _ind_x;  break;
   case 0x82: op = "nop"; type = _imm;    break;
   case 0x83: op = "sax"; type = _ind_x;  break;
   case 0x84: op = "sty"; type = _zero;   break;
   case 0x85: op = "sta"; type = _zero;   break;
   case 0x86: op = "stx"; type = _zero;   break;
   case 0x87: op = "sax"; type = _zero;   break;
   case 0x88: op = "dey"; type = _imp;    break;
   case 0x89: op = "nop"; type = _imm;    break;
   case 0x8a: op = "txa"; type = _imp;    break;
   case 0x8b: op = "ane"; type = _imm;    break;
   case 0x8c: op = "sty"; type = _abs;    break;
   case 0x8d: op = "sta"; type = _abs;    break;
   case 0x8e: op = "stx"; type = _abs;    break;
   case 0x8f: op = "sax"; type = _abs;    break;

   case 0x90: op = "bcc"; type = _rel;    break;
   case 0x91: op = "sta"; type = _ind_y;  break;
   case 0x92: op = "jam"; type = _imp;    break;
   case 0x93: op = "sha"; type = _ind_y;  break;
   case 0x94: op = "sty"; type = _zero_x; break;
   case 0x95: op = "sta"; type = _zero_x; break;
   case 0x96: op = "stx"; type = _zero_y; break;
   case 0x97: op = "sax"; type = _zero_y; break;
   case 0x98: op = "tya"; type = _imp;    break;
   case 0x99: op = "sta"; type = _abs_y;  break;
   case 0x9a: op = "txs"; type = _imp;    break;
   case 0x9b: op = "shs"; type = _abs_y;  break;
   case 0x9c: op = "shy"; type = _abs_x;  break;
   case 0x9d: op = "sta"; type = _abs_x;  break;
   case 0x9e: op = "shx"; type = _abs_y;  break;
   case 0x9f: op = "sha"; type = _abs_y;  break;

   case 0xa0: op = "ldy"; type = _imm;    break;
   case 0xa1: op = "lda"; type = _ind_x;  break;
   case 0xa2: op = "ldx"; type = _imm;    break;
   case 0xa3: op = "lax"; type = _ind_x;  break;
   case 0xa4: op = "ldy"; type = _zero;   break;
   case 0xa5: op = "lda"; type = _zero;   break;
   case 0xa6: op = "ldx"; type = _zero;   break;
   case 0xa7: op = "lax"; type = _zero;   break;
   case 0xa8: op = "tay"; type = _imp;    break;
   case 0xa9: op = "lda"; type = _imm;    break;
   case 0xaa: op = "tax"; type = _imp;    break;
   case 0xab: op = "lxa"; type = _imm;    break;
   case 0xac: op = "ldy"; type = _abs;    break;
   case 0xad: op = "lda"; type = _abs;    break;
   case 0xae: op = "ldx"; type = _abs;    break;
   case 0xaf: op = "lax"; type = _abs;    break;

   case 0xb0: op = "bcs"; type = _rel;    break;
   case 0xb1: op = "lda"; type = _ind_y;  break;
   case 0xb2: op = "jam"; type = _imp;    break;
   case 0xb3: op = "lax"; type = _ind_y;  break;
   case 0xb4: op = "ldy"; type = _zero_x; break;
   case 0xb5: op = "lda"; type = _zero_x; break;
   case 0xb6: op = "ldx"; type = _zero_y; break;
   case 0xb7: op = "lax"; type = _zero_y; break;
   case 0xb8: op = "clv"; type = _imp;    break;
   case 0xb9: op = "lda"; type = _abs_y;  break;
   case 0xba: op = "tsx"; type = _imp;    break;
   case 0xbb: op = "las"; type = _abs_y;  break;
   case 0xbc: op = "ldy"; type = _abs_x;  break;
   case 0xbd: op = "lda"; type = _abs_x;  break;
   case 0xbe: op = "ldx"; type = _abs_y;  break;
   case 0xbf: op = "lax"; type = _abs_y;  break;

   case 0xc0: op = "cpy"; type = _imm;    break;
   case 0xc1: op = "cmp"; type = _ind_x;  break;
   case 0xc2: op = "nop"; type = _imm;    break;
   case 0xc3: op = "dcp"; type = _ind_x;  break;
   case 0xc4: op = "cpy"; type = _zero;   break;
   case 0xc5: op = "cmp"; type = _zero;   break;
   case 0xc6: op = "dec"; type = _zero;   break;
   case 0xc7: op = "dcp"; type = _zero;   break;
   case 0xc8: op = "iny"; type = _imp;    break;
   case 0xc9: op = "cmp"; type = _imm;    break;
   case 0xca: op = "dex"; type = _imp;    break;
   case 0xcb: op = "sbx"; type = _imm;    break;
   case 0xcc: op = "cpy"; type = _abs;    break;
   case 0xcd: op = "cmp"; type = _abs;    break;
   case 0xce: op = "dec"; type = _abs;    break;
   case 0xcf: op = "dcp"; type = _abs;    break;

   case 0xd0: op = "bne"; type = _rel;    break;
   case 0xd1: op = "cmp"; type = _ind_y;  break;
   case 0xd2: op = "jam"; type = _imp;    break;
   case 0xd3: op = "dcp"; type = _ind_y;  break;
   case 0xd4: op = "nop"; type = _zero_x; break;
   case 0xd5: op = "cmp"; type = _zero_x; break;
   case 0xd6: op = "dec"; type = _zero_x; break;
   case 0xd7: op = "dcp"; type = _zero_x; break;
   case 0xd8: op = "cld"; type = _imp;    break;
   case 0xd9: op = "cmp"; type = _abs_y;  break;
   case 0xda: op = "nop"; type = _imp;    break;
   case 0xdb: op = "dcp"; type = _abs_y;  break;
   case 0xdc: op = "nop"; type = _abs_x;  break;
   case 0xdd: op = "cmp"; type = _abs_x;  break;
   case 0xde: op = "dec"; type = _abs_x;  break;
   case 0xdf: op = "dcp"; type = _abs_x;  break;

   case 0xe0: op = "cpx"; type = _imm;    break;
   case 0xe1: op = "sbc"; type = _ind_x;  break;
   case 0xe2: op = "nop"; type = _imm;    break;
   case 0xe3: op = "isb"; type = _ind_x;  break;
   case 0xe4: op = "cpx"; type = _zero;   break;
   case 0xe5: op = "sbc"; type = _zero;   break;
   case 0xe6: op = "inc"; type = _zero;   break;
   case 0xe7: op = "isb"; type = _zero;   break;
   case 0xe8: op = "inx"; type = _imp;    break;
   case 0xe9: op = "sbc"; type = _imm;    break;
   case 0xea: op = "nop"; type = _imp;    break;
   case 0xeb: op = "sbc"; type = _imm;    break;
   case 0xec: op = "cpx"; type = _abs;    break;
   case 0xed: op = "sbc"; type = _abs;    break;
   case 0xee: op = "inc"; type = _abs;    break;
   case 0xef: op = "isb"; type = _abs;    break;

   case 0xf0: op = "beq"; type = _rel;    break;
   case 0xf1: op = "sbc"; type = _ind_y;  break;
   case 0xf2: op = "jam"; type = _imp;    break;
   case 0xf3: op = "isb"; type = _ind_y;  break;
   case 0xf4: op = "nop"; type = _zero_x; break;
   case 0xf5: op = "sbc"; type = _zero_x; break;
   case 0xf6: op = "inc"; type = _zero_x; break;
   case 0xf7: op = "isb"; type = _zero_x; break;
   case 0xf8: op = "sed"; type = _imp;    break;
   case 0xf9: op = "sbc"; type = _abs_y;  break;
   case 0xfa: op = "nop"; type = _imp;    break;
   case 0xfb: op = "isb"; type = _abs_y;  break;
   case 0xfc: op = "nop"; type = _abs_x;  break;
   case 0xfd: op = "sbc"; type = _abs_x;  break;
   case 0xfe: op = "inc"; type = _abs_x;  break;
   case 0xff: op = "isb"; type = _abs_x;  break;
   }

   buf += dis_show_op(buf, op, type);

   buf += sprintf(buf, "%c%c1%c%c%c%c%c %02X %02X %02X %02X\n",
      (P & N_FLAG) ? 'N' : '.',
      (P & V_FLAG) ? 'V' : '.',
      (P & B_FLAG) ? 'B' : '.',
      (P & D_FLAG) ? 'D' : '.',
      (P & I_FLAG) ? 'I' : '.',
      (P & Z_FLAG) ? 'Z' : '.',
      (P & C_FLAG) ? 'C' : '.',
      A, X, Y, S);

   return disasm_buf;
}

#endif /* NES6502_DEBUG */

/*
** $Log: dis6502.c,v $
** Revision 1.2  2001/04/27 14:37:11  neil
** wheeee
**
** Revision 1.1  2001/04/27 12:54:39  neil
** blah
**
** Revision 1.1.1.1  2001/04/27 07:03:54  neil
** initial
**
** Revision 1.11  2000/08/30 14:49:25  matt
** changed output of flags to be more readable
**
** Revision 1.10  2000/08/28 12:53:44  matt
** fixes for disassembler
**
** Revision 1.9  2000/07/25 10:49:38  matt
** fixed zero page Y output
**
** Revision 1.8  2000/07/17 01:52:28  matt
** made sure last line of all source files is a newline
**
** Revision 1.7  2000/07/11 04:26:23  matt
** rewrote to fill up a static buffer, rather than use log_printf
**
** Revision 1.6  2000/07/10 05:15:58  matt
** fixed a bug in indirect x/y disassembly
**
** Revision 1.5  2000/07/05 12:06:23  matt
** cosmetic changes
**
** Revision 1.4  2000/06/09 15:12:25  matt
** initial revision
**
*/


// Nofrendo: input.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/input.c: Input emulation (joypads)
**
*/



static input_t ports[2];
static int strobe = 0;


void input_write(uint32 address, uint8 value)
{
    value &= 1;

    if (!value && strobe)
    {
        ports[0].reads = 0;
        ports[1].reads = 0;
    }

    strobe = value;
}

uint8 input_read(uint32 address)
{
    /* 0x4016 = JOY0, 0x4017 = JOY1 */
    input_t *port = &ports[address & 1];
    unsigned retval = 0;
    unsigned value = 0;

    if (port->type == NES_JOYPAD)
    {
        value = port->state;
    }

    /* mask out left/right simultaneous keypresses */
    if ((value & NES_PAD_UP) && (value & NES_PAD_DOWN))
        value &= ~(NES_PAD_UP | NES_PAD_DOWN);

    if ((value & NES_PAD_LEFT) && (value & NES_PAD_RIGHT))
        value &= ~(NES_PAD_LEFT | NES_PAD_RIGHT);

    /* return (0x40 | value) due to bus conflicts */
    retval |= (0x40 | ((value >> port->reads++) & 1));

    if (address == 0x4017 && port->type == NES_ZAPPER) // JOY1 also manages the zapper
    {
        retval |= port->state;
    }

    return retval;
}

void input_connect(int port, nes_dev_t type)
{
    ports[port & 1].type = type;
    ports[port & 1].reads = 0;
    ports[port & 1].state = 0;
}

void input_update(int port, int state)
{
    ports[port & 1].state = state;
}

input_t *input_init(void)
{
    input_connect(0, NES_JOYPAD);
    input_connect(1, NES_NOTHING);
    return (input_t *)ports;
}

void input_reset(void)
{
    ports[0].reads = ports[1].reads = 0;
    ports[0].state = ports[1].state = 0;
}


// Nofrendo: mem.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/mem.c: Memory emulation
**
*/
#pragma GCC diagnostic ignored "-Warray-bounds="



static mem_t mem;


static void dummy_write(uint32 address, uint8 value)
{
   UNUSED(address);
   UNUSED(value);
}

/* read/write handlers for standard NES */
static const mem_read_handler_t read_handlers[] =
{
   { 0x2000, 0x3FFF, ppu_read   },
   { 0x4000, 0x4015, apu_read   },
   { 0x4016, 0x4017, input_read },
   LAST_MEMORY_HANDLER
};

static const mem_write_handler_t write_handlers[] =
{
   { 0x2000, 0x3FFF, ppu_write   },
   { 0x4014, 0x4014, ppu_write   },
   { 0x4016, 0x4016, input_write },
   { 0x4000, 0x4017, apu_write   },
   { 0x8000, 0xFFFF, dummy_write },
   LAST_MEMORY_HANDLER
};

/* Set 2KB memory page */
void mem_setpage(uint32 page, uint8 *ptr)
{
   if (page >= MEM_PAGECOUNT)
   {
      MESSAGE_ERROR("Invalid CPU page #%d (max: %d) !\n", (int)page, MEM_PAGECOUNT);
      return;
   }

   if (ptr == MEM_PAGE_NOT_MAPPED)
   {
      mem.pages[page] = mem.dummy - (page * MEM_PAGESIZE);
      mem.flags[page] &= ~MEM_PAGE_HAS_MEMORY;
   }
   else
   {
      mem.pages[page] = ptr - (page * MEM_PAGESIZE);
      mem.flags[page] |= MEM_PAGE_HAS_MEMORY;
   }
}

/* Get 2KB memory page */
uint8 *mem_getpage(uint32 page)
{
   if (page >= MEM_PAGECOUNT)
   {
      MESSAGE_ERROR("Invalid CPU page #%d (max: %d) !\n", (int)page, MEM_PAGECOUNT);
      return MEM_PAGE_NOT_MAPPED;
   }

   if (mem.flags[page] & MEM_PAGE_HAS_MEMORY)
   {
      return mem.pages[page] + (page * MEM_PAGESIZE);
   }

   return MEM_PAGE_NOT_MAPPED;
}

/* read a byte of 6502 memory space */
uint8 mem_getbyte(uint32 address)
{
   uint32 flags = mem.flags[address >> MEM_PAGESHIFT];

   if (flags & MEM_PAGE_HAS_READ_HANDLER)
   {
      for (mem_read_handler_t *mr = mem.read_handlers; mr->handler != NULL; mr++)
      {
         if (address >= mr->min_range && address <= mr->max_range)
            return mr->handler(address);
      }
   }

   if (flags & MEM_PAGE_HAS_MEMORY)
   {
      return mem.pages[address >> MEM_PAGESHIFT][address];
   }

   MESSAGE_DEBUG("Read unmapped region: $%4X\n", address);
   return 0xFF;
}

/* write a byte of data to 6502 memory space */
void mem_putbyte(uint32 address, uint8 value)
{
   uint32 flags = mem.flags[address >> MEM_PAGESHIFT];

   if (flags & MEM_PAGE_HAS_WRITE_HANDLER)
   {
      for (mem_write_handler_t *mw = mem.write_handlers; mw->handler != NULL; mw++)
      {
         if (address >= mw->min_range && address <= mw->max_range)
         {
            mw->handler(address, value);
            return;
         }
      }
   }

   if (flags & MEM_PAGE_HAS_MEMORY)
   {
      mem.pages[address >> MEM_PAGESHIFT][address] = value;
      return;
   }

   MESSAGE_DEBUG("Write to unmapped region: $%2X to $%4X\n", address, value);
}

uint32 mem_getword(uint32 address)
{
   return mem_getbyte(address + 1) << 8 | mem_getbyte(address);
}

void mem_reset(void)
{
   memset(mem.ram, 0, MEM_RAMSIZE);

   mem_setpage(0, mem.ram); // $000 - $7FF
   mem_setpage(1, mem.ram); // $800 - $FFF mirror
   mem_setpage(2, mem.ram); // $1000 - $07FF mirror
   mem_setpage(3, mem.ram); // $1800 - $1FFF mirror

   for (size_t i = 4; i < MEM_PAGECOUNT; ++i)
   {
      mem_setpage(i, MEM_PAGE_NOT_MAPPED);
   }

   mem_read_handler_t *mem_r = mem.read_handlers;
   mem_write_handler_t *mem_w = mem.write_handlers;
   mapper_t *mapper = nes_getptr()->mapper;

   // NES cartridge handlers
   if (mapper)
   {
      for (size_t i = 0; i < 4 && mapper->mem_read[i].handler; i++)
         *mem_r++ = mapper->mem_read[i];
      for (size_t i = 0; i < 4 && mapper->mem_write[i].handler; i++)
         *mem_w++ = mapper->mem_write[i];
   }

   // NES hardware handlers
   for (size_t i = 0; i < MEM_HANDLERS_MAX - 5 && read_handlers[i].handler; i++)
      *mem_r++ = read_handlers[i];
   for (size_t i = 0; i < MEM_HANDLERS_MAX - 5 && write_handlers[i].handler; i++)
      *mem_w++ = write_handlers[i];

   mem_r->handler = NULL;
   mem_w->handler = NULL;

   // Mark pages if they contain handlers (used for fast access in nes6502)
   for (mem_read_handler_t *mr = mem.read_handlers; mr < mem_r; mr++)
   {
      for (int i = mr->min_range; i < mr->max_range; i++)
         mem.flags[i >> MEM_PAGESHIFT] |= MEM_PAGE_HAS_READ_HANDLER;
   }
   for (mem_write_handler_t *mw = mem.write_handlers; mw < mem_w; mw++)
   {
      for (int i = mw->min_range; i < mw->max_range; i++)
         mem.flags[i >> MEM_PAGESHIFT] |= MEM_PAGE_HAS_WRITE_HANDLER;
   }
}

mem_t *mem_init_(void)
{
   // Don't care if the alloc fails, dummy is just a safety net
   mem.dummy = (uint8*)malloc(MEM_PAGESIZE);
   mem_reset();
   return &mem;
}

void mem_shutdown(void)
{
   free(mem.dummy);
   mem.dummy = NULL;
}


// Nofrendo: mmc.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/mmc.c: Mapper emulation
**
*/


// Nofrendo: mappers.h

extern mapintf_t map0_intf, map1_intf, map2_intf, map3_intf, map4_intf;
static mapintf_t *const mappers[]={&map0_intf,&map1_intf,&map2_intf,&map3_intf,&map4_intf,NULL};




static mapper_t mapper;
static rom_t *cart;

/* PRG-ROM/RAM bankswitching */
void mmc_bankprg(unsigned size, unsigned address, int bank, uint8 *base)
{
   // ASSERT(size == 8 || size == 16 || size == 32);
   int banks = 16;

   // if (base == PRG_ANY)
   //    base = cart->prg_rom_banks ? PRG_ROM : PRG_RAM;

   if (base == PRG_ROM)
   {
      base = cart->prg_rom;
      banks = cart->prg_rom_banks;
   }
   else if (base == PRG_RAM)
   {
      base = cart->prg_ram;
      banks = cart->prg_ram_banks;
   }

   banks /= (size / 8);

   if (bank < 0)
      bank += banks;

   if (base == NULL || banks == 0 || bank < 0) // || bank > banks)
   {
      MESSAGE_ERROR("MMC: Bogus PRG mapping! Address: $%04X, Size: %dKB, Bank: %d, Banks: %d, Base: %p\n",
         address, size, bank, banks, base);
      return;
   }

   bank %= banks;
   base += bank * (size * 1024);

   for (size_t i = 0, num = (size * 1024 / MEM_PAGESIZE); i < num; ++i)
   {
      mem_setpage((address >> MEM_PAGESHIFT) + i, &base[i * MEM_PAGESIZE]);
   }
}

/* CHR-ROM/RAM bankswitching */
void mmc_bankchr(unsigned size, unsigned address, int bank, uint8 *base)
{
   // ASSERT(size == 1 || size == 2 || size == 4 || size == 8);
   int banks = 128;

   if (base == CHR_ANY)
      base = cart->chr_rom_banks ? CHR_ROM : CHR_RAM;

   if (base == CHR_ROM)
   {
      base = cart->chr_rom;
      banks = cart->chr_rom_banks;
   }
   else if (base == CHR_RAM)
   {
      base = cart->chr_ram;
      banks = cart->chr_ram_banks;
   }

   banks *= (8 / size);

   if (bank < 0)
      bank += banks;

   if (base == NULL || banks == 0 || bank < 0) // || bank > banks)
   {
      MESSAGE_ERROR("MMC: Bogus CHR mapping! Address: $%04X, Size: %dKB, Bank: %d, Banks: %d, Base: %p\n",
         address, size, bank, banks, base);
      return;
   }

   bank %= banks;
   base += bank * (size * 1024);

   for (size_t i = 0; i < size; ++i)
   {
      ppu_setpage((address >> PPU_PAGESHIFT) + i, &base[i * PPU_PAGESIZE]);
   }
}

/* Mapper initialization routine */
void mmc_reset(void)
{
   /* Switch PRG-RAM into CPU space */
   if (cart->prg_ram_banks > 0)
      mmc_bankprg(8, 0x6000, 0, PRG_RAM);

   /* Switch PRG-ROM into CPU space */
   if (cart->prg_rom_banks > 1)
   {
      mmc_bankprg(16, 0x8000,  0, PRG_ROM);
      mmc_bankprg(16, 0xC000, -1, PRG_ROM);
   }
   else if (cart->prg_rom_banks == 1)
   {
      mmc_bankprg(8, 0xE000,  0, PRG_ROM);
   }

   /* Switch CHR-ROM/RAM into PPU space */
   mmc_bankchr(8, 0x0000, 0, CHR_ANY);

   /* Setup name table mirroring */
   ppu_setmirroring((ppu_mirror_t)cart->mirroring);

   /* Clear special callbacks */
   ppu_setlatchfunc(NULL);
   ppu_setvreadfunc(NULL);
   nes_settimer(NULL, 0);
   apu_setext(NULL);

   /* The mapper's init will undo all we've just done, oh well :) */
   if (mapper.init)
      mapper.init(cart);
}

void mmc_shutdown()
{
   //
}

mapper_t *mmc_init(rom_t *_cart)
{
   int mapper_number = _cart->mapper_number;

   mapper.number = -1;

   for (int i = 0; mappers[i]; i++)
   {
      if (mappers[i]->number == mapper_number)
      {
         mapper = *mappers[i]; // Copy
         cart = _cart;

         MESSAGE_INFO("MMC: Mapper %s (iNES %03d)\n", mapper.name, mapper.number);
         MESSAGE_INFO("MMC: PRG-ROM: %d banks\n", cart->prg_rom_banks);
         MESSAGE_INFO("MMC: PRG-RAM: %d banks\n", cart->prg_ram_banks);
         if (cart->chr_rom_banks > 0)
            MESSAGE_INFO("MMC: CHR-ROM: %d banks\n", cart->chr_rom_banks);
         else
            MESSAGE_INFO("MMC: CHR-RAM: %d banks\n", cart->chr_ram_banks);

         return &mapper;
      }
   }

   MESSAGE_ERROR("MMC: Unsupported mapper %03d\n", mapper_number);
   return NULL;
}


// Nofrendo: nes.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes.c: NES console emulation
**
*/



static nes_t nes;
extern void cyd_nes_line(const uint8 *pixels, int line);

nes_t *nes_getptr(void)
{
    return &nes;
}

/* run emulation for one frame */
void nes_emulate(bool draw)
{
    draw = draw && nes.vidbuf != NULL;

    while (nes.scanline < nes.scanlines_per_frame)
    {
        // Running a little bit ahead seems to fix both Battletoads games...
        int elapsed_cycles = nes6502_execute(86 - 12);

        ppu_renderline(nes.vidbuf, nes.scanline, draw);
        if (draw && nes.scanline < 240) cyd_nes_line(nes.vidbuf + NES_SCREEN_OVERDRAW, nes.scanline);

        if (nes.scanline == 241)
        {
            elapsed_cycles += nes6502_execute(6);
            if (nes.ppu->ctrl0 & PPU_CTRL0F_NMI)
                nes6502_nmi();

            if (nes.mapper->vblank)
                nes.mapper->vblank(&nes);
        }

        if (nes.mapper->hblank)
        {
            // Mappers use various techniques to detect horizontal blank and we can't accommodate
            // all of them unfortunately. But ~86 cycles seems to work fine for everything tested.
            elapsed_cycles += nes6502_execute(86 - elapsed_cycles);
            nes.mapper->hblank(&nes);
        }

        nes.cycles += nes.cycles_per_scanline;

        elapsed_cycles += nes6502_execute(nes.cycles - elapsed_cycles);
        apu_fc_advance(elapsed_cycles);
        nes.cycles -= elapsed_cycles;

        ppu_endline();
        nes.scanline++;
    }

    nes.scanline = 0;

    if (draw && nes.blit_func)
        nes.blit_func(nes.vidbuf);

    apu_emulate();
}

uint8 *nes_setvidbuf(uint8 *vidbuf)
{
    uint8 *prevbuf = nes.vidbuf;
    nes.vidbuf = vidbuf;
    return prevbuf;
}

/* This sets a timer to be fired every `period` cpu cycles. It is NOT accurate. */
void nes_settimer(nes_timer_t *func, int period)
{
    nes.timer_func = func;
    nes.timer_period = period;
}

/* insert a cart into the NES */
int nes_insertcart(rom_t *cart)
{
    int status = 0;

    /* rom file */
    nes.cart = cart;
    if (NULL == nes.cart)
    {
        status = -1;
        goto _fail;
    }

    /* mapper */
    nes.mapper = mmc_init(nes.cart);
    if (NULL == nes.mapper)
    {
        status = -2;
        goto _fail;
    }

    /* Detect system type */
    if (nes.system == SYS_DETECT && nes.cart->system != SYS_UNKNOWN)
    {
        nes.system = (nes_type_t)nes.cart->system;
    }

    if (nes.system == SYS_UNKNOWN)
        MESSAGE_INFO("NES: System type: UNKNOWN  (NTSC-U)\n");
    else if (nes.system == SYS_NES_NTSC)
        MESSAGE_INFO("NES: System type: NES-NTSC (NTSC-U)\n");
    else if (nes.system == SYS_NES_PAL)
        MESSAGE_INFO("NES: System type: NES-PAL  (PAL)\n");
    else if (nes.system == SYS_FAMICOM)
        MESSAGE_INFO("NES: System type: FAMICOM  (NTSC-J)\n");

    /* Apply proper system timings (See https://wiki.nesdev.com/w/index.php/Cycle_reference_chart) */
    if (nes.system == SYS_NES_PAL)
    {
        nes.cpu_clock = NES_CPU_CLOCK_PAL;
        nes.refresh_rate = NES_REFRESH_RATE_PAL;
        nes.scanlines_per_frame = NES_SCANLINES_PAL;
        nes.cycles_per_scanline = nes.cpu_clock / nes.refresh_rate / nes.scanlines_per_frame;
        nes.overscan = 0;
    }
    else
    {
        nes.cpu_clock = NES_CPU_CLOCK_NTSC;
        nes.refresh_rate = NES_REFRESH_RATE_NTSC;
        nes.scanlines_per_frame = NES_SCANLINES_NTSC;
        nes.cycles_per_scanline = nes.cpu_clock / nes.refresh_rate / nes.scanlines_per_frame;
        nes.overscan = 8;
    }

    /* Load BIOS file if required (currently only for Famicom Disk System) */
    if (nes.cart->type == ROM_TYPE_FDS)
    {
        if (nes.fds_bios == NULL)
        {
            // TO DO: Try biosfile = dirname(filename) / disksys.rom
            status = -3;
            goto _fail;
        }
        FILE *fp = fopen(nes.fds_bios, "rb");
        if (!fp || !fread(nes.cart->prg_rom, ROM_PRG_BANK_SIZE, nes.cart->prg_rom_banks, fp))
        {
            MESSAGE_ERROR("NES: BIOS file load failed from '%s'.\n", nes.fds_bios);
            status = -3;
            fclose(fp);
            goto _fail;
        }
        fclose(fp);
        MESSAGE_INFO("NES: BIOS file loaded from '%s'.\n", nes.fds_bios);
    }

    nes_reset(true);

    return status;

_fail:
    nes_shutdown();
    return status;
}

/* Load a ROM file */
int nes_loadfile(const char *filename)
{
    return nes_insertcart(rom_loadfile(filename));
}

/* Reset NES hardware */
void nes_reset(bool hard_reset)
{
    if (hard_reset)
    {
        if (nes.cart->chr_ram_banks > 0)
            memset(nes.cart->chr_ram, 0, nes.cart->chr_ram_banks * ROM_CHR_BANK_SIZE);
        if (nes.cart->prg_ram_banks > 0)
            memset(nes.cart->prg_ram, 0, nes.cart->prg_ram_banks * ROM_PRG_BANK_SIZE);
    }

    apu_reset();
    ppu_reset();
    mem_reset();
    mmc_reset();
    input_reset();
    nes6502_reset();

    nes.vidbuf = NULL;
    nes.scanline = 241;
    nes.cycles = 0;

    /* if we're using VRAM, let the PPU know */
    nes.ppu->vram_present = (nes.cart->chr_rom_banks == 0);

    MESSAGE_INFO("NES: System reset (%s)\n", hard_reset ? "hard" : "soft");
}

/* Shutdown NES */
void nes_shutdown(void)
{
    mmc_shutdown();
    mem_shutdown();
    ppu_shutdown();
    apu_shutdown();
    nes6502_shutdown();
    rom_free();
}

/* Initialize NES CPU, hardware, etc. */
nes_t *nes_init(nes_type_t system, int sample_rate, bool stereo, const char *fds_bios)
{
    memset(&nes, 0, sizeof(nes_t));

    nes.system = system;
    nes.refresh_rate = 60;

    /* memory */
    nes.mem = mem_init_();
    if (NULL == nes.mem)
        goto _fail;

    /* cpu */
    nes.cpu = nes6502_init(nes.mem->pages);
    if (NULL == nes.cpu)
        goto _fail;

    /* ppu */
    nes.ppu = ppu_init();
    if (NULL == nes.ppu)
        goto _fail;

    /* apu */
    nes.apu = apu_init(sample_rate, stereo);
    if (NULL == nes.apu)
        goto _fail;

    /* input */
    nes.input = input_init();
    if (NULL == nes.input)
        goto _fail;

    /* fds */
    if (fds_bios)
        nes.fds_bios = strdup(fds_bios);

    MESSAGE_INFO("NES: System initialized!\n");
    return &nes;

_fail:
    MESSAGE_ERROR("NES: System initialized failed!\n");
    nes_shutdown();
    return NULL;
}


// Nofrendo: ppu.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/ppu.c: Graphics emulation (PPU)
**
*/



/* PPU access */
#define PPU_MEM_READ(x)      (ppu.page[(x) >> PPU_PAGESHIFT][(x)])
#define PPU_MEM_WRITE(x,v)   (ppu.page[(x) >> PPU_PAGESHIFT][(x)] = (v))

/* Background (color 0) and solid sprite pixel flags */
#define BG_TRANS             (0x80)
#define SP_PIXEL             (0x40)
#define BG_CLEAR(V)          ((V) & BG_TRANS)
#define BG_SOLID(V)          (0 == BG_CLEAR(V))
#define SP_CLEAR(V)          (0 == ((V) & SP_PIXEL))

/* Full BG color */
#define FULLBG               (ppu.palette[0] | BG_TRANS)

/* Runtime settings */
#undef OPT
#define OPT(n)                (ppu.options[(n)])

#define INLINE static inline __attribute__((__always_inline__))

static const uint8 mirroring_maps[][4] = {
   [PPU_MIRROR_SCR0] = {0, 0, 0, 0},
   [PPU_MIRROR_SCR1] = {1, 1, 1, 1},
   [PPU_MIRROR_HORI] = {0, 0, 1, 1},
   [PPU_MIRROR_VERT] = {0, 1, 0, 1},
   [PPU_MIRROR_FOUR] = {0, 1, 2, 3},
};

/* the NES PPU */
static ppu_t ppu;


#ifndef PPU_MEM_READ
INLINE uint8 PPU_MEM_READ(uint32 x)
{
   if (ppu.vreadfunc)
      return ppu.vreadfunc(x, ppu.page[x >> 10][x]);
   else
      return ppu.page[x >> 10][x];
}
#endif

void ppu_setcontext(const ppu_t *src)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

void ppu_getcontext(ppu_t *dest)
{
   MESSAGE_ERROR("%s: Not implemented!\n", __func__);
}

void ppu_setpage(uint32 page, uint8 *location)
{
   if (page >= PPU_PAGECOUNT || location == NULL)
   {
      MESSAGE_ERROR("Invalid PPU page #%d!\n", (int)page);
      return;
   }
   ppu.page[page] = location - (page << PPU_PAGESHIFT);

   /* Setup mirror if required (8-11 <=> 12-15) */
   if (page >= 12)
      ppu.page[page - 4] = location - ((page - 4) << PPU_PAGESHIFT);
   else if (page >= 8)
      ppu.page[page + 4] = location - ((page + 4) << PPU_PAGESHIFT);
}

uint8 *ppu_getpage(uint32 page)
{
   if (page >= PPU_PAGECOUNT || ppu.page[page] == NULL)
   {
      MESSAGE_ERROR("Invalid PPU page #%d!\n", (int)page);
      return NULL;
   }
   return ppu.page[page] + (page << PPU_PAGESHIFT);
}

void ppu_setnametable(uint8 index, uint8 table)
{
   index &= 3;
   table &= 3;
   ppu.nt_map[index] = table;
   ppu_setpage(8 + index, ppu.nametab + (table * PPU_PAGESIZE));
}

uint8 *ppu_getnametable(uint8 table)
{
   return ppu.nametab + ((table & 3) * PPU_PAGESIZE);
}

void ppu_setmirroring(ppu_mirror_t type)
{
   const uint8 *map = mirroring_maps[type % 5];
   ppu_setnametable(0, map[0]);
   ppu_setnametable(1, map[1]);
   ppu_setnametable(2, map[2]);
   ppu_setnametable(3, map[3]);
}

INLINE void ppu_oamdma(uint8 value)
{
   uint32 cpu_address = (uint32) (value << 8);

   for (size_t i = 0; i < 256; ++i)
      ppu.oam[ppu.oam_addr++] = mem_getbyte(cpu_address++);

   // This is unlike other emulators or documented behavior. Workaround for something, maybe?
   // cpu_address -= 256;
   // if ((ppu.oam_addr >> 2) & 1) {
   //    for (oam_loc = 4; oam_loc < 8; oam_loc++)
   //       ppu.oam[oam_loc] = mem_getbyte(cpu_address++);
   //    cpu_address += 248;
   //    for (oam_loc = 0; oam_loc < 4; oam_loc++)
   //       ppu.oam[oam_loc] = mem_getbyte(cpu_address++);
   // } else {
   //    for (oam_loc = 0; oam_loc < 8; oam_loc++)
   //       ppu.oam[oam_loc] = mem_getbyte(cpu_address++);
   // }

   /* make the CPU spin for DMA cycles */
   nes6502_burn(513);
}

/* Read from $2000-$2007 */
uint8 ppu_read(uint32 address)
{
   uint8 value;

   /* handle mirrored reads up to $3FFF */
   switch (address & 0x2007)
   {
   case PPU_STAT:
      value = (ppu.stat & 0xE0) | (ppu.latch & 0x1F);

      if (ppu.strikeflag)
      {
         if (nes6502_getcycles() >= ppu.strike_cycle)
            value |= PPU_STATF_STRIKE;
      }

      /* clear both vblank flag and vram address flipflop */
      ppu.stat &= ~PPU_STATF_VBLANK;
      ppu.flipflop = 0;
      break;

   case PPU_VDATA:
      /* buffered VRAM reads */
      value = ppu.latch = ppu.vdata_latch;

      /* VRAM only accessible during VBL */
      if ((ppu.bg_on || ppu.obj_on) && !ppu.vram_accessible)
      {
         ppu.vdata_latch = 0xFF;
         MESSAGE_DEBUG("VRAM read at $%04X, scanline %d\n",
                        ppu.vaddr, nes_getptr()->scanline);
      }
      else
      {
         uint32 addr = ppu.vaddr;
         if (addr >= 0x3000)
            addr -= 0x1000;
         ppu.vdata_latch = PPU_MEM_READ(addr);
      }

      ppu.vaddr += ppu.vaddr_inc;
      ppu.vaddr &= 0x3FFF;
      break;

   case PPU_OAMDATA:
   case PPU_CTRL0:
   case PPU_CTRL1:
   case PPU_OAMADDR:
   case PPU_SCROLL:
   case PPU_VADDR:
   default:
      value = ppu.latch;
      break;
   }

   return value;
}

/* Write to $2000-$2007 and $4014 */
void ppu_write(uint32 address, uint8 value)
{
   // Special case for the one $4000 address...
   if (address == PPU_OAMDMA) {
      ppu_oamdma(value);
      return;
   }

   /* write goes into ppu latch... */
   ppu.latch = value;

   switch (address & 0x2007)
   {
   case PPU_CTRL0:
      ppu.ctrl0 = value;

      ppu.obj_height = (value & PPU_CTRL0F_OBJ16) ? 16 : 8;
      ppu.bg_base = (value & PPU_CTRL0F_BGADDR) ? 0x1000 : 0;
      ppu.obj_base = (value & PPU_CTRL0F_OBJADDR) ? 0x1000 : 0;
      ppu.vaddr_inc = (value & PPU_CTRL0F_ADDRINC) ? 32 : 1;
      ppu.nametab_base = (value & PPU_CTRL0F_NAMETAB);

      /* Mask out bits 10 & 11 in the ppu latch */
      ppu.vaddr_latch &= ~0x0C00;
      ppu.vaddr_latch |= ((value & 3) << 10);
      break;

   case PPU_CTRL1:
      ppu.ctrl1 = value;

      ppu.obj_on = (value & PPU_CTRL1F_OBJON) ? true : false;
      ppu.bg_on = (value & PPU_CTRL1F_BGON) ? true : false;
      ppu.left_obj_on = (value & PPU_CTRL1F_OBJMASK) ? true : false;
      ppu.left_bg_on = (value & PPU_CTRL1F_BGMASK) ? true : false;
      break;

   case PPU_OAMADDR:
      ppu.oam_addr = value;
      break;

   case PPU_OAMDATA:
      ppu.oam[ppu.oam_addr++] = value;
      break;

   case PPU_SCROLL:
      if (0 == ppu.flipflop)
      {
         /* Mask out bits 4 - 0 in the ppu latch */
         ppu.vaddr_latch &= ~0x001F;
         ppu.vaddr_latch |= (value >> 3);    /* Tile number */
         ppu.tile_xofs = (value & 7);  /* Tile offset (0-7 pix) */
      }
      else
      {
         /* Mask out bits 14-12 and 9-5 in the ppu latch */
         ppu.vaddr_latch &= ~0x73E0;
         ppu.vaddr_latch |= ((value & 0xF8) << 2);   /* Tile number */
         ppu.vaddr_latch |= ((value & 7) << 12);     /* Tile offset (0-7 pix) */
      }

      ppu.flipflop ^= 1;
      break;

   case PPU_VADDR:
      if (0 == ppu.flipflop)
      {
         /* Mask out bits 15-8 in ppu latch */
         ppu.vaddr_latch &= ~0xFF00;
         ppu.vaddr_latch |= ((value & 0x3F) << 8);
      }
      else
      {
         /* Mask out bits 7-0 in ppu latch */
         ppu.vaddr_latch &= ~0x00FF;
         ppu.vaddr_latch |= value;
         ppu.vaddr = ppu.vaddr_latch;
      }

      ppu.flipflop ^= 1;
      break;

   case PPU_VDATA:
      if (ppu.vaddr < 0x3F00)
      {
         /* VRAM only accessible during scanlines 241-260 */
         if ((ppu.bg_on || ppu.obj_on) && !ppu.vram_accessible)
         {
            MESSAGE_DEBUG("VRAM write to $%04X, scanline %d\n",
                           ppu.vaddr, nes_getptr()->scanline);
            PPU_MEM_WRITE(ppu.vaddr, 0xFF); /* corrupt */
         }
         else
         {
            uint32 addr = ppu.vaddr;

            if (false == ppu.vram_present && addr >= 0x3000)
               ppu.vaddr -= 0x1000;

            PPU_MEM_WRITE(addr, value);
         }
      }
      else
      {
         if (0 == (ppu.vaddr & 0x0F))
         {
            for (int i = 0; i < 8; i ++)
               ppu.palette[i << 2] = (value & 0x3F) | BG_TRANS;
         }
         else if (ppu.vaddr & 3)
         {
            ppu.palette[ppu.vaddr & 0x1F] = value & 0x3F;
         }
      }

      ppu.vaddr += ppu.vaddr_inc;
      ppu.vaddr &= 0x3FFF;
      break;

   default:
      break;
   }
}

void ppu_setopt(ppu_option_t n, int val)
{
   // Some options need special care
   switch (n)
   {
      default:
      break;
   }

   ppu.options[n] = val;
}

int ppu_getopt(ppu_option_t n)
{
   return ppu.options[n];
}

void ppu_setlatchfunc(ppu_latchfunc_t func)
{
   ppu.latchfunc = func;
}

void ppu_setvreadfunc(ppu_vreadfunc_t func)
{
   ppu.vreadfunc = func;
}

/* rendering routines */
INLINE uint32 get_patpix(uint32 tile_addr)
{
   uint32 pat1 = PPU_MEM_READ(tile_addr);
   uint32 pat2 = PPU_MEM_READ(tile_addr + 8);
   return ((pat2 & 0xAA) << 8) | ((pat2 & 0x55) << 1)
        | ((pat1 & 0xAA) << 7) | ((pat1 & 0x55) << 0);
}

INLINE void build_tile_colors(bool flip, uint32 pattern, uint8 *colors)
{
   /* swap pixels around if our tile is flipped */
   if (flip)
   {
      colors[7] = (pattern >> 14) & 3;
      colors[6] = (pattern >> 6) & 3;
      colors[5] = (pattern >> 12) & 3;
      colors[4] = (pattern >> 4) & 3;
      colors[3] = (pattern >> 10) & 3;
      colors[2] = (pattern >> 2) & 3;
      colors[1] = (pattern >> 8) & 3;
      colors[0] = pattern & 3;
   }
   else
   {
      colors[0] = (pattern >> 14) & 3;
      colors[1] = (pattern >> 6) & 3;
      colors[2] = (pattern >> 12) & 3;
      colors[3] = (pattern >> 4) & 3;
      colors[4] = (pattern >> 10) & 3;
      colors[5] = (pattern >> 2) & 3;
      colors[6] = (pattern >> 8) & 3;
      colors[7] = pattern & 3;
   }
}

/* we render a scanline of graphics first so we know exactly
** where the sprite 0 strike is going to occur (in terms of
** cpu cycles), using the relation that 3 pixels == 1 cpu cycle
*/
INLINE void check_strike(uint8 *surface, uint8 attrib, uint32 pattern)
{
   uint8 colors[8];

   /* Flag already set */
   if (ppu.strikeflag)
      return;

   /* sprite is 100% transparent */
   if (0 == pattern)
      return;

   build_tile_colors(attrib & OAMF_HFLIP, pattern, colors);

   for (int i = 0; i < 8; i++)
   {
      if (colors[i] && (!surface || BG_SOLID(surface[i])))
      {
         /* 3 pixels per cpu cycle */
         ppu.strike_cycle = nes6502_getcycles() + (i / 3);
         ppu.strikeflag = true;
         return;
      }
   }
}

INLINE void draw_bgtile(uint8 *surface, uint32 pattern, const uint8 *colors)
{
   *surface++ = colors[(pattern >> 14) & 3];
   *surface++ = colors[(pattern >> 6) & 3];
   *surface++ = colors[(pattern >> 12) & 3];
   *surface++ = colors[(pattern >> 4) & 3];
   *surface++ = colors[(pattern >> 10) & 3];
   *surface++ = colors[(pattern >> 2) & 3];
   *surface++ = colors[(pattern >> 8) & 3];
   *surface   = colors[pattern & 3];
}

INLINE void draw_oamtile(uint8 *surface, uint8 attrib, uint32 pattern, const uint8 *col_tbl)
{
   uint8 colors[8];

   /* sprite is 100% transparent */
   if (0 == pattern)
      return;

   build_tile_colors(attrib & OAMF_HFLIP, pattern, colors);

   /* draw the character */
   if (attrib & OAMF_BEHIND)
   {
      if (colors[0])  surface[0] = SP_PIXEL | (BG_CLEAR(surface[0]) ? col_tbl[colors[0]] : surface[0]);
      if (colors[1])  surface[1] = SP_PIXEL | (BG_CLEAR(surface[1]) ? col_tbl[colors[1]] : surface[1]);
      if (colors[2])  surface[2] = SP_PIXEL | (BG_CLEAR(surface[2]) ? col_tbl[colors[2]] : surface[2]);
      if (colors[3])  surface[3] = SP_PIXEL | (BG_CLEAR(surface[3]) ? col_tbl[colors[3]] : surface[3]);
      if (colors[4])  surface[4] = SP_PIXEL | (BG_CLEAR(surface[4]) ? col_tbl[colors[4]] : surface[4]);
      if (colors[5])  surface[5] = SP_PIXEL | (BG_CLEAR(surface[5]) ? col_tbl[colors[5]] : surface[5]);
      if (colors[6])  surface[6] = SP_PIXEL | (BG_CLEAR(surface[6]) ? col_tbl[colors[6]] : surface[6]);
      if (colors[7])  surface[7] = SP_PIXEL | (BG_CLEAR(surface[7]) ? col_tbl[colors[7]] : surface[7]);
   }
   else
   {
      if (colors[0] && SP_CLEAR(surface[0]))  surface[0] = SP_PIXEL | col_tbl[colors[0]];
      if (colors[1] && SP_CLEAR(surface[1]))  surface[1] = SP_PIXEL | col_tbl[colors[1]];
      if (colors[2] && SP_CLEAR(surface[2]))  surface[2] = SP_PIXEL | col_tbl[colors[2]];
      if (colors[3] && SP_CLEAR(surface[3]))  surface[3] = SP_PIXEL | col_tbl[colors[3]];
      if (colors[4] && SP_CLEAR(surface[4]))  surface[4] = SP_PIXEL | col_tbl[colors[4]];
      if (colors[5] && SP_CLEAR(surface[5]))  surface[5] = SP_PIXEL | col_tbl[colors[5]];
      if (colors[6] && SP_CLEAR(surface[6]))  surface[6] = SP_PIXEL | col_tbl[colors[6]];
      if (colors[7] && SP_CLEAR(surface[7]))  surface[7] = SP_PIXEL | col_tbl[colors[7]];
   }
}

INLINE void ppu_renderbg(uint8 *vidbuf)
{
   /* draw a line of transparent background color if bg is disabled */
   if (!ppu.bg_on)
   {
      memset(vidbuf, FULLBG, NES_SCREEN_WIDTH);
      return;
   }

   uint8 *bmp_ptr = vidbuf - ppu.tile_xofs; /* scroll x */
   uint32 x_tile = ppu.vaddr & 0x1F;
   uint32 refresh_vaddr = 0x2000 + (ppu.vaddr & 0x0FE0); /* mask out x tile */
   uint32 bg_offset = ((ppu.vaddr >> 12) & 7) + ppu.bg_base; /* offset in y tile */
   uint32 attrib_base = (refresh_vaddr & 0x2C00) + 0x3C0 + (((ppu.vaddr >> 5) & 0x1C) << 1);
   uint32 attrib_addr = attrib_base + (x_tile >> 2);
   uint32 attrib = PPU_MEM_READ(attrib_addr); attrib_addr++;
   uint32 attrib_shift = (x_tile & 2) + (((ppu.vaddr >> 5) & 2) << 1);
   uint32 col_high = ((attrib >> attrib_shift) & 3) << 2;

   /* ppu fetches 33 tiles */
   for (int tile_num = 0; tile_num < 33; tile_num++)
   {
      /* Tile number from nametable */
      int tile_index = PPU_MEM_READ(refresh_vaddr + x_tile);

      /* Handle $FD/$FE magic tile CHR-ROM switching (MMC2/MMC4) */
      if (ppu.latchfunc && (tile_index == 0xFD || tile_index == 0xFE))
         ppu.latchfunc(ppu.bg_base, tile_index);

      /* Fetch tile and draw it */
      draw_bgtile(bmp_ptr, get_patpix(bg_offset + (tile_index << 4)), ppu.palette + col_high);
      bmp_ptr += 8;

      x_tile++;

      if (0 == (x_tile & 1))     /* check every 2 tiles */
      {
         if (0 == (x_tile & 3))  /* check every 4 tiles */
         {
            if (32 == x_tile)    /* check every 32 tiles */
            {
               x_tile = 0;
               refresh_vaddr ^= (1 << 10); /* switch nametable */
               attrib_base ^= (1 << 10);
               attrib_addr = attrib_base;
            }

            /* Get the attribute byte */
            attrib = PPU_MEM_READ(attrib_addr); attrib_addr++;
         }

         attrib_shift ^= 2;
         col_high = ((attrib >> attrib_shift) & 3) << 2;
      }
   }

   /* Blank left hand column if need be */
   if (!ppu.left_bg_on)
   {
      memset(vidbuf, FULLBG, 8);
      ppu.left_bg_counter++;
   }
}

/* TODO: fetch valid OAM a scanline before, like the Real Thing */
INLINE void ppu_renderoam(uint8 *vidbuf, int scanline, bool draw)
{
   if (!ppu.obj_on)
      return;

   int sprite_height = ppu.obj_height;
   int sprite_offset = ppu.obj_base;
   uint8 savecol[8];

   /* Left column masking enabled, save first 8 pixels to reapply at the end */
   if (draw && !ppu.left_obj_on)
      memcpy(&savecol, vidbuf, 8);

   for (int sprite_num = 0, count = 0; sprite_num < 64; sprite_num++)
   {
      ppu_obj_t *sprite = (ppu_obj_t *)ppu.oam + sprite_num;

      int sprite_y = sprite->y_loc + 1;
      int tile_index = sprite->tile;

      /* Check to see if sprite is out of range */
      if ((sprite_y > scanline) || (sprite_y <= (scanline - sprite_height))
          || (0 == sprite_y) || (sprite_y >= 240))
         continue;

      /* Handle $FD/$FE magic tile CHR-ROM switching (MMC2/MMC4) */
      if (ppu.latchfunc && (tile_index == 0xFD || tile_index == 0xFE))
         ppu.latchfunc(sprite_offset, tile_index);

      int tile_addr, y_offset;

      /* 8x16 even sprites use $0000, odd use $1000 */
      if (16 == sprite_height)
         tile_addr = ((tile_index & 1) << 12) | ((tile_index & 0xFE) << 4);
      else
         tile_addr = sprite_offset + (tile_index << 4);

      /* Calculate offset (line within the sprite) */
      y_offset = scanline - sprite_y;
      if (y_offset > 7)
         y_offset += 8;

      /* Account for vertical flippage */
      if (sprite->attr & OAMF_VFLIP)
      {
         if (16 == sprite_height)
            y_offset -= 23;
         else
            y_offset -= 7;

         tile_addr -= y_offset;
      }
      else
      {
         tile_addr += y_offset;
      }

      /* Check for a strike on sprite 0 if strike flag isn't set */
      if (sprite_num == 0 && !ppu.strikeflag)
      {
         check_strike(draw ? vidbuf + sprite->x_loc : NULL, sprite->attr, get_patpix(tile_addr));
      }

      /* If we don't draw to buffer then we're done after sprite 0 */
      if (!draw)
         return;

      /* Fetch tile and draw it */
      draw_oamtile(
         vidbuf + sprite->x_loc,
         sprite->attr,
         get_patpix(tile_addr),
         ppu.palette + 16 + ((sprite->attr & 3) << 2));

      /* maximum of 8 sprites per scanline */
      if (OPT(PPU_LIMIT_SPRITES) && ++count == PPU_MAXSPRITE)
      {
         ppu.stat |= PPU_STATF_MAXSPRITE;
         break;
      }
   }

   /* Mask left columns if necessary */
   if (draw && !ppu.left_obj_on)
      memcpy(vidbuf, &savecol, 8);
}

bool ppu_enabled(void)
{
   return (ppu.bg_on || ppu.obj_on);
}

void ppu_endline(void)
{
   /* modify vram address at end of scanline */
   if (ppu.scanline < 240 && (ppu.bg_on || ppu.obj_on))
   {
      /* check for max 3 bit y tile offset */
      if (7 == (ppu.vaddr >> 12))
      {
         switch ((ppu.vaddr >> 5) & 0x1F)
         {
            case 29:
               ppu.vaddr &= ~0x73E0;   /* clear y tile and offset */
               ppu.vaddr ^= 0x0800;    /* toggle nametable */
               break;
            case 31:
               ppu.vaddr &= ~0x73E0;   /* clear y tile and offset */
               break;
            default:
               ppu.vaddr &= ~0x7000;   /* clear y tile offset */
               ppu.vaddr += 0x20;      /* increment y tile */
         }
      }
      else
      {
         ppu.vaddr += 0x1000;       /* increment tile y offset */
      }
   }
}

void ppu_renderline(uint8 *bmp, int scanline, bool draw_flag)
{
   ppu.scanline = scanline;

   // Draw visible line
   if (scanline < 240)
   {
      /* Lower the Max Sprite per scanline flag */
      ppu.stat &= ~PPU_STATF_MAXSPRITE;

      /* start scanline - transfer ppu latch into vaddr */
      if (ppu.bg_on || ppu.obj_on)
      {
         if (scanline == 0)
            ppu.vaddr = ppu.vaddr_latch;
         else
            ppu.vaddr = (ppu.vaddr & ~0x041F) | (ppu.vaddr_latch & 0x041F);
      }

      uint8 *vidbuf = bmp + NES_SCREEN_OVERDRAW;

      if (draw_flag && OPT(PPU_DRAW_BACKGROUND))
         ppu_renderbg(vidbuf);

      /* TODO: fetch obj data 1 scanline before */
      ppu_renderoam(vidbuf, scanline, draw_flag && OPT(PPU_DRAW_SPRITES));
   }
   // Vertical Blank
   else if (scanline == 241)
   {
      ppu.stat |= PPU_STATF_VBLANK;
      ppu.vram_accessible = true;
   }
   // End of frame
   else if (scanline == ppu.scanlines - 1)
   {
      ppu.stat &= ~PPU_STATF_VBLANK;
      ppu.strikeflag = false;
      ppu.strike_cycle = (uint32) -1;
      ppu.vram_accessible = false;
      ppu.left_bg_counter = 0;
   }
}

void ppu_reset(void)
{
   memset(ppu.nametab, 0, 0x400 * 4);
   memset(ppu.oam, 0, 0x100);

   ppu.ctrl0 = 0;
   ppu.ctrl1 = PPU_CTRL1F_OBJON | PPU_CTRL1F_BGON;
   ppu.stat = 0;
   ppu.flipflop = 0;
   ppu.vaddr = ppu.vaddr_latch = 0x2000;
   ppu.oam_addr = 0;
   ppu.tile_xofs = 0;
   ppu.latch = 0;
   ppu.vram_accessible = true;
   ppu.scanlines = nes_getptr()->scanlines_per_frame;
}

ppu_t *ppu_init(void)
{
   memset(&ppu, 0, sizeof(ppu_t));

   ppu.nametab = (uint8*)malloc(0x400 * 4);
   if (!ppu.nametab)
      return NULL;

   ppu_setopt(PPU_DRAW_BACKGROUND, true);
   ppu_setopt(PPU_DRAW_SPRITES, true);
   ppu_setopt(PPU_LIMIT_SPRITES, true);

   return &ppu;
}

void ppu_shutdown(void)
{
   free(ppu.nametab);
   ppu.nametab = NULL;
}




/*************************************************/
/* TODO: all this stuff should go somewhere else */
/*************************************************/
static void draw_box(uint8 *bmp, int x, int y, int height)
{
   int i;
   uint8 *vid;

   vid = NES_SCREEN_GETPTR(bmp, x, y);

   for (i = 0; i < 10; i++)
      *vid++ = PPU_GUI_GRAY;
   vid += (NES_SCREEN_PITCH - 10);
   for (i = 0; i < height; i++)
   {
      vid[0] = vid[9] = PPU_GUI_GRAY;
      vid += NES_SCREEN_PITCH;
   }
   for (i = 0; i < 10; i++)
      *vid++ = PPU_GUI_GRAY;
}

static void draw_deadsprite(uint8 *bmp, int x, int y, int height)
{
   int i, j, index;
   uint8 *vid;
   uint8 colbuf[8] = { PPU_GUI_BLACK, PPU_GUI_BLACK, PPU_GUI_BLACK, PPU_GUI_BLACK,
                       PPU_GUI_BLACK, PPU_GUI_BLACK, PPU_GUI_BLACK, PPU_GUI_DKGRAY };

   vid = NES_SCREEN_GETPTR(bmp, x, y);

   for (i = 0; i < height; i++)
   {
      index = i;

      if (height == 16)
         index >>= 1;

      for (j = 0; j < 8; j++)
      {
         *(vid + j) = colbuf[index++];
         index &= 7;
      }

      vid += NES_SCREEN_PITCH;
   }
}

static void draw_sprite(uint8 *bmp, int x, int y, uint8 tile_num, uint8 attrib)
{
   int line, height;
   int col_high, tile_addr;
   uint8 *vid;

   vid = NES_SCREEN_GETPTR(bmp, x, y);

   /* Get upper two bits of color */
   col_high = ((attrib & 3) << 2);

   /* 8x16 even sprites use $0000, odd use $1000 */
   height = ppu.obj_height;
   if (16 == height)
      tile_addr = ((tile_num & 1) << 12) | ((tile_num & 0xFE) << 4);
   /* else just use the offset from $2000 */
   else
      tile_addr = ppu.obj_base + (tile_num << 4);

   for (line = 0; line < height; line++)
   {
      if (line == 8)
         tile_addr += 8;

      draw_bgtile(vid, get_patpix(tile_addr), ppu.palette + 16 + col_high);
      //draw_oamtile(vid, attrib, data_ptr[0], data_ptr[8], ppu.palette + 16 + col_high);

      tile_addr++;
      vid += NES_SCREEN_PITCH;
   }
}

void ppu_dumpoam(uint8 *bmp, int x_loc, int y_loc)
{
   int sprite, x_pos, y_pos, height;
   ppu_obj_t *spr_ptr;

   spr_ptr = (ppu_obj_t *) ppu.oam;
   height = ppu.obj_height;

   for (sprite = 0; sprite < 64; sprite++)
   {
      x_pos = ((sprite & 0x0F) << 3) + (sprite & 0x0F) + x_loc;
      if (height == 16)
         y_pos = (sprite & 0xF0) + (sprite >> 4) + y_loc;
      else
         y_pos = ((sprite & 0xF0) >> 1) + (sprite >> 4) + y_loc;

      draw_box(bmp, x_pos, y_pos, height);

      if (spr_ptr->y_loc && spr_ptr->y_loc < 240)
         draw_sprite(bmp, x_pos + 1, y_pos + 1, spr_ptr->tile, spr_ptr->attr);
      else
         draw_deadsprite(bmp, x_pos + 1, y_pos + 1, height);

      spr_ptr++;
   }
}

void ppu_dumpbg(uint8 *bmp, int x_loc, int y_loc)
{
   //
}


// Nofrendo: rom.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/rom.c: NES file loader (ROM, FDS, NSF, SAV, etc)
**
*/

#include <stdio.h>


// Nofrendo: database.h
// ###################################################################################
// #
// # Mesen Game Database
// #
// # Automatically generated database based on Nestopia's DB and NesCartDB
// #
// # Generated on 2020-05-02 using:
// #     -NewRisingSun's NES 2.0 header database (2020-04-26)
// #     -NesCartDB (dated 2017-08-21)
// #     -Nestopia UE's latest DB (dated 2015-10-22)
// #
// # Fields: CRC, System, Board, PCB, Chip, Mapper, PrgRomSize, ChrRomSize, ChrRamSize, WorkRamSize, SaveRamSize, Battery, Mirroring, Controller Type, Bus Conflicts, SubMapper, VsSystemType, PpuModel
// #
// ###################################################################################
// Source: https://raw.githubusercontent.com/SourMesen/Mesen/master/GUI.NET/Dependencies/MesenDB.txt


// Retro-Go changes:
// Things irrelevant to us have been removed (to save on flash):
//  - Systems: VSSystem, Playchoice, VT*, Dendy
//  - Fields: Controller Type, Bus Conflicts, VsSystemType, PpuModel
//  - Combined work ram and save ram

// #include "nes/nes.h"

typedef struct __attribute__((packed))
{
    uint32_t crc;
    uint32_t system:2;      // 0 - 3
    uint32_t mapper:8;      // 0 - 255
    uint32_t submap:3;      // 0 - 7
    uint32_t mirror:3;      // 0 - 4
    uint32_t battery:1;     // 0 - 1
    uint32_t prg_rom:10;    // 0 - 512
    uint32_t prg_ram:4;     // 0 - 8
    int16_t  chr_rom:10;    // -1 - 256
    int16_t  chr_ram:6;     // -1 - 16
} db_game_t;

// This will integer round to the nearest 8 which is what we use internally
#define BANK(x) ((uint32)((x) > 0 ? ((x) + 7) / 8 : (x)))

// This wrapper might seem unecessary but it is to reorder values to better pack them
#define ENTRY(crc, sys, map, d, e, f, g, h, batt, mirr, sub) {crc, sys, map, ((uint32_t)(sub) & 7u), mirr, batt, BANK(d), BANK(g > h ? g : h), (int16_t)BANK(e), (int16_t)BANK(f)}

// CYD: retain metadata for the mapper implementations included in this port (0–4).
static const db_game_t games_database[] =
{
    // CRC, System, Mapper, PrgRomSize, ChrRomSize, ChrRamSize, WorkRamSize, SaveRamSize, Battery, Mirroring, SubMapper
    ENTRY(0x000B7B60, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x001388B3, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0021EBA8, SYS_NES_PAL, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0021ED29, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00263E3C, SYS_NES_NTSC, 4, 512, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00514347, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00737729, SYS_NES_NTSC, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00763EF6, SYS_NES_NTSC, 1, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x007BB58A, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x00837960, SYS_NES_NTSC, 4, 256, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x008E2D30, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00AD1189, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00BECBFE, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00C76093, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x00E95D86, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0101D156, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x011537CA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0115EAF0, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0118D870, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0123BFFE, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0143EEB4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x01461C7F, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x01518223, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x015D4555, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x01609F57, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x016C93D8, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x018A8699, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x01934171, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x019F531B, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x01A2A609, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x01B4CA89, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x01B87025, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x01E62AE2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x01F63D1A, SYS_NES_NTSC, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0212CA04, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x02207FA2, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x022589B9, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x023A5A32, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x023F36C6, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x02589598, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x026C1E1A, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x026DBF97, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x026E41C5, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x028374F2, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x02863604, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x02B9E7C2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x02BC030E, SYS_NES_NTSC, 0, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x02C2220C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x02CC3973, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x02D7976B, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x02E0ADA4, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x02EE3706, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x030B8EDA, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x03272E9B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x032AE256, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x03341509, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0354868A, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x035DC2E9, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0373AA21, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x039426A8, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x039B4A9C, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x03B8DEFA, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x03D56CF7, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x03E2898F, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x03E9C033, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x03F899CD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x03FB57B6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x040ABC34, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x04109355, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x04142764, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x042107A8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0430DB08, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x045E8CD8, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x04766130, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x04B7CAAF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x04BE2206, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x04D800DA, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x04F3354D, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x0504B007, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x051CD5F2, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x052AE3F5, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x05378607, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0546BD12, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x054CB4EB, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x058F23A2, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x059E0CDF, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x05A688C8, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x05A8434E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x05A9D7A5, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x05CE560C, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x06130A0E, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x063E5653, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x06689AA4, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x06961BE4, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x06D72C83, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x06F15215, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x06F3CA14, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x06F70455, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0719260C, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x071D4C2D, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x073A0EBE, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x074306F5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x074EC424, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0751D47D, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x078864F2, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x078B3E8E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x078CED30, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x07910BF9, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0794F2A5, SYS_FAMICOM, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x07977186, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x07AC930F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x07C98AB5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x07D92C31, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0809E07E, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x082626ED, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x083E4FC1, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x08439D55, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x084F61CD, SYS_FAMICOM, 0, 8, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0851843D, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x085DE7C9, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x089E97B2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x08D53FEC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x08D9DDAB, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x08E11357, SYS_FAMICOM, 3, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x08F3544B, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0902C8F0, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x091ED5A9, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x092EC15C, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0939852F, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x093E845F, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x09475BF9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x09663DC5, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x096D8364, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x096FAFDA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0973F714, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x098BC195, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x099B8CAA, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x09C083B7, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x09C1FC7D, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x09CA75FB, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x09FFDF45, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0A0121DC, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0A090C11, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0A0926BD, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0A3FC393, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0A42D84F, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0A73A792, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0A7E62D4, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0AA1D73D, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0AA209C0, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x0ABDD5CA, SYS_FAMICOM, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0AC1AA8F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0ACC007E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0AE3CC5E, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0AE6C9E2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0B01C96D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0B0C4573, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0B13658B, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0B1A8E70, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0B3513A0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0B404915, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0B58880C, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0B6443D4, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0B8E8649, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0B8F8128, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0BCAA4D7, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0BF31DD8, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0C1FE23D, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0C2E7863, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C401790, SYS_FAMICOM, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C462638, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C548E97, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0C54AB9D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0C5F3973, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C783F0C, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C7A7B3E, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x0C918A65, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0C928C0E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0CADB202, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x0CBB550D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0CD79B71, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x0CE9CA00, SYS_NES_NTSC, 4, 64, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0CEB9526, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0CF47926, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0D14285A, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0D3482D7, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0D5CCE53, SYS_NES_NTSC, 1, 32, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0D6F3712, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0D77A2A4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0D9F5BD1, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0DA00298, SYS_FAMICOM, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0DA0E723, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0DA28A50, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x0DC53188, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0E0060C8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0E153C87, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0E197A5E, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x0E3B9491, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0E598956, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0E86CDB9, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0E87B8D7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0E88C118, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0E891078, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0E945FA1, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0E997CF6, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0EA56EAD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0EA5E3FA, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0EAA7515, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0EC70C7C, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0ED27E38, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0ED96F42, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0EDB2A70, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0EF730E7, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0F1CC048, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0F3B89E3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0F5410E3, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x0F5F1F86, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x0F86FEB4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x0F877A8C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x0FA20273, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0FC8E9B7, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0FCFC04D, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0FD6BFC8, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x0FEC90D2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x10180072, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1027C432, SYS_FAMICOM, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x103E7E7F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x10522C7B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x10650239, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1066B66D, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1088D198, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x109F1ACC, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x10BAEEF3, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x10BD7F35, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x10C06E27, SYS_NES_NTSC, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x10CB935F, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x10D62149, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x10F25E07, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1117CE85, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x1162C238, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1185215B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x11ACC41A, SYS_NES_NTSC, 0, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x11B55D1C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x11C9AC37, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x11ED6E02, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x12078AFD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1208E754, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x12481CC0, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1248326D, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1261E5A4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x126EBF66, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x12748678, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x127D76F4, SYS_NES_PAL, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x12906664, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x12B57E82, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x12C096C0, SYS_NES_NTSC, 2, 64, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0x12C6D5C7, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x12D1F888, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x12E6CB79, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x12EE543E, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x131E67E7, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13332BFA, SYS_NES_NTSC, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1335CB05, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1347D6C9, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x1352F1B9, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1353A134, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x137EB720, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x138862C5, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x138F0BB0, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1394DED0, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1394F57E, SYS_NES_NTSC, 1, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x139B15BA, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13C2ABF3, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13C6617E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13C774DD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13D96CBF, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13DEF8D9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x13E01649, SYS_NES_PAL, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x13E09D7A, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x13E2DA4F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x13E8F24A, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x13F8C418, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x140CDEFF, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1411005B, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x14255C57, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1425D7F4, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x14374128, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x144DD305, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x145A9A6C, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x148F42C7, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x149C0EC3, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x14A8E405, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x14CD576E, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x14D71ACB, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x14DCA057, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1512E0B1, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x15141401, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x153BA1BC, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1542D79B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1545BD13, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x156DF4FB, SYS_NES_NTSC, 4, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x157AAA5A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1590CF62, SYS_NES_PAL, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x15A1CBB0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x15C43F78, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x15CF5900, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x15DDAD01, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x15DE054B, SYS_NES_NTSC, 0, 16, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x15F0D3F1, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x15F9138F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x15FB4D82, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x161D717B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x162CCBD0, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x162F328E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x163ECCAE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1657C053, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1675A6C1, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1677D21D, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x167BBF41, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1687EB87, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x169697FB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x16A0A3A3, SYS_FAMICOM, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x16E93F39, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x16EBA50A, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x171251E3, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x17389E3D, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x174F860A, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x175EDA0B, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1771EA8F, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1773F76D, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1774EBB8, SYS_NES_NTSC, 2, 48, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x178A61DB, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x178DBA78, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x179A0D57, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x17E013A2, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x18027A1F, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x181D8CDF, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1829616A, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x187821EA, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x187E9D07, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x189ACA12, SYS_NES_NTSC, 3, 16, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0x18A04825, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x18A2E74F, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x18A885B0, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x18A9F0D9, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x18AA4541, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x18B249E5, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x18D44BBA, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x19074D1D, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x190E52FF, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x19158CDD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1918F689, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x192D546F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x19411BD7, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x1956F2CC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1973AEA8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x198C2F41, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x1992D163, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x19A7F794, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x19CE7F12, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x19F4CA6B, SYS_NES_NTSC, 1, 128, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1A018A26, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1A1D3CA2, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1A2EA6B9, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1A39343C, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1A3A22A1, SYS_NES_NTSC, 0, 4, -1, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x1A70B79E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1A757C16, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1A7E97ED, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1AA0DBAF, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1AB4BEF4, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1AC701B5, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1ADD955A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1AE7B933, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1B0909AB, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x1B421E9C, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1B45A73E, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1B71CCDB, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1B7BD879, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1B932BEA, SYS_NES_PAL, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1BB0E3D5, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1BB9F39E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1BFAE7A6, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1C14ADC6, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1C2A58FF, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1C31DD60, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1C66BAF6, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1C9EA55C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1CA6D4C2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1CB9A019, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1CBD5116, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1CD627F2, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1CF48EF1, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1D0F4D6B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1D20A5C6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D2D93FF, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D41CC8C, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1D54B1D6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D5B03A5, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1D664A65, SYS_NES_NTSC, 1, 32, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D6805CC, SYS_NES_NTSC, 1, 64, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D6DECCC, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D89610E, SYS_FAMICOM, 4, 128, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D8BF724, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1D90849B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1DA2C17B, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x1DA98519, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1DAB6162, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1DAC6208, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1DB07C0D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1DBAFE5D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1DBD1D2B, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1E407387, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1E4576CE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1E472E7A, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1E4D3831, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1EBB5B42, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1ED48C5C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x1ED5C801, SYS_NES_PAL, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1ED7D6BE, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1EE57B0E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1F20DF6E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1F2D9DB7, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1F3C61BA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1F589DF1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1F6660E6, SYS_NES_PAL, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1F674C1A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1F6EA423, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x1F74EA6C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1FA8C4A4, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1FDDFB4B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x1FEF81D9, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x1FF251AE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x1FF449DB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x20353E63, SYS_NES_NTSC, 1, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2055971A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2059B2A3, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2061772A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x206DB218, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x207DD1C4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x207E618C, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x208DF309, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x20912907, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x209F3587, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x20A5219B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x20AF7E1A, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x20C5D187, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x20C795EB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x20CC079D, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x20D98817, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x20FCB4E4, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x21178D4D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0x213CB3FB, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x215581C3, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x21684965, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x219DFABF, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x21BA8CE6, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x21DD2174, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x21E28F50, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x21F2A1A6, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2220E14A, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2225C20F, SYS_NES_NTSC, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x227CF577, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x22A228BD, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x22A711C6, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x22AB9694, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x22C50F32, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x22D7C95E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x22EEEC6D, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x22F95FF1, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x22FAA285, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2337F45E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2370C0A9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x238C5D7A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x238E1848, SYS_NES_NTSC, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x239971D1, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x23AD6818, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x23B87A6D, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x23BEFF5E, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x23BF0507, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x23C3FB2D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x23D17F5E, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x23D60F64, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x23D91BC6, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x23E9C736, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x23F38647, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x23F4B48F, SYS_FAMICOM, 4, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x24032C59, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x240863B9, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x240C6DE8, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x240DE736, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2419483A, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x244DCB2D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x24598791, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x24673747, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x246C0CA6, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2470402B, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2472C3EB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x24826927, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x248566A7, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x24B00036, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x24BA90CA, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x24C5EF30, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x24EECC15, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x24F4F397, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x250F7913, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x252FFD12, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2538D860, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2545214C, SYS_NES_NTSC, 1, 64, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x25468546, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x254CC196, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2554F9FD, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x256392F1, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x25678547, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x25952141, SYS_NES_NTSC, 4, 512, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x259CFDFE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x25E26057, SYS_NES_NTSC, 4, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x25EDAF5C, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26049798, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x262B5A1D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x262F31AC, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x263AC8A0, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x264F26B1, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2651F227, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x265B230E, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26796758, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x267DE4CC, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x268D6D7C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x268E39D0, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26A2D515, SYS_NES_NTSC, 1, 64, 16, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26BB1C8C, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x26BD6EC6, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26BFED27, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26CEC726, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x26D3082C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26E39935, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26E82008, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x26F38C2C, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x270EAED5, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x272A1063, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2746B39E, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2772F17C, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x27738241, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27777635, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x27AA3933, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x27C16011, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27D14A54, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x27D34A57, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27DB76BC, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27DDF227, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x27F01BF2, SYS_NES_NTSC, 1, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27F3A202, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27F71D87, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x27F8D0D2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x280689D6, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x280AD3C5, SYS_NES_PAL, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x283D7727, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x28492586, SYS_NES_PAL, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x284BC8E5, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x284E65E8, SYS_NES_NTSC, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x2856111F, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2858933B, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x28B2F467, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x28B6A043, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x28C1D3D5, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x28C2DFCE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x28C79009, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x28F9B41F, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x28FB71AE, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x28FC0F77, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x29003686, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x290DF36D, SYS_NES_NTSC, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2915FAF0, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0x291BCD7D, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x292BCE21, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2969A5C1, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x297198B9, SYS_FAMICOM, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x29B1FDFC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x29DE87AF, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x29E173FF, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x29EC0FD1, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x29F81288, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A059EEB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2A0C9105, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2A1919FE, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A201CF4, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A30D066, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2A3CA509, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A46B57F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2A5312D6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2A561F41, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A72A051, SYS_NES_NTSC, 4, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A86004F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2A971204, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x2AC5233C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2AC87283, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2AE97660, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2AED0656, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B11E0B0, SYS_FAMICOM, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B1497DC, SYS_NES_PAL, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B160BF0, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B20B022, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B20ED9B, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2B462010, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B4D80AE, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B6E1DA8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2B9BC5C6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BA86F76, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2BB08BCA, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BB6A0F8, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2BC25D5A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BC67AA8, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BCF2132, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BD30289, SYS_NES_NTSC, 4, 64, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BE254E9, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2BF07493, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BF0F9C5, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BF61C53, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2BFB1186, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C043781, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2C06DB7D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2C088DC5, SYS_NES_PAL, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C163614, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x2C19B3C1, SYS_NES_NTSC, 1, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C2DDFB4, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C33161D, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C5908A7, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C5FAC1C, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2C7D68F3, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2CA86503, SYS_NES_NTSC, 2, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2CAAE01C, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2CAD075E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2CC408D8, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D020965, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D1FEE70, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D273AA4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2D2A7B46, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D2F91B8, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D41EF92, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2D664D99, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D69B08A, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D75C7A9, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D782595, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x2D815920, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D83C43C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2D855C33, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2DB7C31E, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2DBB054D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2DC05A6F, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2DC331A2, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2DD71ACB, SYS_NES_NTSC, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x2DDC2DC3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2DEB12B8, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0x2DFF7FDC, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E0741B6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E0F51AF, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E1E7FD8, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E22071C, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2E2ACAE9, SYS_FAMICOM, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E4CCF46, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E5768C9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E6301ED, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E68ACFC, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2E6B1432, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x2E6EE98D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2E6F1A75, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2E8B0E0E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2EA8CC16, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x2EBB1C40, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2EC1BED7, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2EC1E92E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2F06FDD7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2F24B4EE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2F2D1FA9, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2F2E30F7, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2F462388, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x2F504958, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2F55BE88, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x2F66E302, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2F698C4D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x2F95D72B, SYS_NES_NTSC, 4, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2FC1ABAE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2FD2E632, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2FE20D79, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x2FFDE228, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x30008503, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x303D4371, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x303D483D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x304FA926, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3057B904, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x305B4E62, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x30A225A8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x30B827C1, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x30C5E6CF, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x30C7F729, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x30CDE8EB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x30F7ED38, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x31957AE4, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x31B44C65, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x31C7AD13, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x31D755B3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x32086826, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x322C9F6A, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x322F723A, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x3256114C, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x325C3E52, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x326AB3B6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3271F470, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3275FD7E, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x327DDDEC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x329C0349, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x32CF4307, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x32D11749, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x32DAA9BB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x32E02CB8, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x32E92DD4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x32FA246F, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x32FB0583, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x330DE468, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x331BCC87, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3322105A, SYS_NES_NTSC, 1, 32, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x332C47E0, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x333C48A0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x33536E85, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x33839BC0, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x33878F0B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x338B6133, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x339437F6, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x33F84EB9, SYS_NES_NTSC, 1, 256, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x340341AE, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x340713DD, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3417EC46, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x34540318, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x34629104, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3488A174, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x348D3FF1, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3491253E, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x34BB757B, SYS_NES_PAL, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x34C1E893, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x34C22E01, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x34DEBDFD, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x34EAB034, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x34F94A8C, SYS_NES_NTSC, 4, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x350D835E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x35476E87, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x356D5AB2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x358E29DD, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x35B6FEBF, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x35C41CD4, SYS_NES_NTSC, 1, 128, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x35C6F574, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x35DA0A07, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x35EFF4ED, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x35EFFD0E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x36024195, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x360AA8B4, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x36584C96, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x367566CE, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x368C3A96, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3690FEDC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x36C3B13A, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x36CA3102, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0x36F3E5FA, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3704C1B9, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x37088EFF, SYS_NES_NTSC, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x37313A4B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x37397194, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3747CD0B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x376605B6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x376C9FCC, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x37A5EB52, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x37BA3261, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x37C474D5, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x37CB1801, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x37E24797, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x37F59450, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x37FD1FD5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3824F7A5, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x38336451, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3836EEAC, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x38431BF6, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x38645C11, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x3869E598, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x386FEA13, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3877CE9E, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x387D3408, SYS_NES_NTSC, 2, 512, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0x38810A91, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x38946C43, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x389F40BD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x38B590E4, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x38B9DC71, SYS_NES_NTSC, 3, 32, 24, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x38BFC03C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x38DE7053, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3901D467, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x391AA1B8, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x39328BAA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x395BE496, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x396F0D59, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x398B8182, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x39BB6616, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x39C26720, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x39D43261, SYS_NES_PAL, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x39D74458, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x39F6AE18, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3A024B2A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3A0965B1, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3A34900D, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3A60A9A2, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3A6577CD, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3A8723B9, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3AC0830A, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B0F4DB2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3B1A7EEF, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B341B9C, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B34D264, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B3F88F0, SYS_NES_NTSC, 1, 64, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B752B6C, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B7F5B3B, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3B833CCA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 8, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0x3B90D11E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3BB31E38, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3BBFF3A6, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3BE244EF, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3BE91A23, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3BF08F1B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3BF55966, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3C04E8EF, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3C0C7FFD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3C201DCC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3C5BE639, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3CBE8BDD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3CC4AB3C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3CC9E65A, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3CCB5D57, SYS_FAMICOM, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3CD6BB0E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3CF67AEC, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3CF749DE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D0337BA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3D0996B2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D16979B, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D1C4894, SYS_NES_NTSC, 4, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D2E6A7B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3D4B64F1, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D564757, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3D57CB40, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3D5FBD64, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3D95D866, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3DA2085E, SYS_FAMICOM, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3DBD6DAF, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3DC64CC0, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x3DCADA42, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3DE9BB55, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x3E00A373, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3E03466B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3E470FE0, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E5673E1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E58A87E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E595BD2, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3E6F0173, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E785DC3, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E95BA25, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3E9D567B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3ECA3DDA, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3ECDB1F7, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3ED2DD12, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3EDCF7E8, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3EFF62E4, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F0C8136, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F0FD764, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F20B2B5, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F23C194, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3F2BDA65, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F45C309, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x3F56A392, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F57E040, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F78037C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F7977D5, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x3F7AD415, SYS_FAMICOM, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3F9524EC, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3FA96277, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3FC1DC19, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x3FE272FB, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3FEA656A, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3FF04490, SYS_NES_NTSC, 1, 128, 72, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x3FF10E3D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x3FF44F87, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x3FFA5762, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x400858B9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x401349A8, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x401521F7, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x401EC2C3, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4022C94E, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4032FA0C, SYS_NES_NTSC, 1, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x40498C2C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x404B2E8B, SYS_NES_NTSC, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0x4057C51B, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x4061D767, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x40684E95, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x407449DA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x40AAE7E2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x40BFA660, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x40C0815B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x40CCAE9B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x40D159B6, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x40DAFCBA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x40ED2A9D, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x41324F94, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x41462D21, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x41496EBD, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x4156A3CD, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x415E5109, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x41632CB6, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x416EEAB6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x417271A8, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x4178497A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x418B1090, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x419461D0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x41CC30A7, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x41D88B6C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x41F5D38D, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x42110147, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4214AB84, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4232C609, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4233B70E, SYS_NES_NTSC, 0, 16, 8, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x423ADA8E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x423FEDF3, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x426B8C70, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x42728718, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x428155DB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x42EDE8CB, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4318A2F8, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x431A5F59, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x43287E79, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x43539A3C, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x435AEEC6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4379EEFB, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x437E7B69, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x43ACE5A4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x43B0080B, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x43B0944B, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x43CFE6AB, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x43D01C10, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x43D30C2F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x441DE6D8, SYS_NES_PAL, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x44340DA6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x443FC6CD, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4477B906, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x449D046E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x44A6CA07, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x44B060DA, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x44D21F83, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x44DC9F5C, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x44F34172, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x44F92026, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4536FE1C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x455CA7DE, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x456120AC, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x45714979, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x457CFF46, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4582F22E, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x45878D7F, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x459D0C2A, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x45A41784, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x45A9DB6F, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x45F03D2E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x46135141, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4640EBE0, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4642DDA6, SYS_NES_NTSC, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x46480432, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x464A67AB, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x465E5483, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x466EFDC2, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4681691A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x46931EA0, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x46A01115, SYS_NES_NTSC, 0, 8, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x46BE52E3, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x46C47C6B, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x46E0D37D, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x46E9CACD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x46F30F2D, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4706DB1D, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x47232739, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x472B9734, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x4751A751, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x475C4E4B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x476E022B, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x47B6A39F, SYS_NES_PAL, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x47F7F860, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x47FD88CF, SYS_NES_PAL, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x481519B1, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4823EEFE, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x482C79AF, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x482D45CD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x482DA740, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x48349B0B, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x484A60DB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x484B03DB, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x484D149F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x485AC098, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4864C304, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x48721074, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x489D19AB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x489DB86E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x489EF6A2, SYS_NES_NTSC, 1, 32, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x48B8EE58, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x48E904D0, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x48F0419B, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x48F68D40, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x491ACB83, SYS_NES_NTSC, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x491CD95E, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0x493BD2FF, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4942BDA8, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x498187B6, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4989D551, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x49AEB3A6, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x49F745E0, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x49FD2867, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4A6E8161, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4A99B47E, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4AC46E46, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4ACDF560, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4AEA40F7, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4AF7183D, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4AF742FA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B039FD0, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B0DACCE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B143FB6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B1AA202, SYS_NES_NTSC, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4B1ED62E, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4B2CA0E8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B34E777, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4B5177E9, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4B750880, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4BAB6CB4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4BB6B430, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4BB9B840, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4BF72F9D, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x4C0E8BBB, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4C1BFF78, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4C1E44B0, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4C2BA67C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4C7FDD56, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4C91050C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4C9824C4, SYS_NES_NTSC, 4, 512, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4CAF31FA, SYS_NES_NTSC, 1, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4CB3E559, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4D1AC58C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4D1DF589, SYS_NES_PAL, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4D29FFF1, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4D2C4C89, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4D345422, SYS_NES_PAL, 1, 32, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x4D3982BC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4D3FBA78, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4D4AA705, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4D7D896C, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4D825E11, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4DA380E5, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4DCD15EE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4DD23C0E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4DD2E5AD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4DFD949E, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4E2118E4, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4E22368D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x4E42F13A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x4E44FF44, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4E5257D7, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4E60CC36, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4E6B9078, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4E77733A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4E7A6181, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4E959173, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4E99CEA4, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4EC0FECC, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4ECD4624, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4ED3C6F1, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4ED5AA56, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4EEBE327, SYS_NES_NTSC, 1, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x4EF429CC, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x4F032933, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4F089E8A, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4F16C504, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4F33DF4D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4F42D622, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4F42DB87, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x4F467410, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4F48B240, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4F9DBBE5, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x4FBBE319, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x4FBBFA74, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x50529768, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x506E259D, SYS_NES_NTSC, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x50893B58, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x509E6032, SYS_NES_PAL, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x50A1B3FE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x50CCC8ED, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x50CCDA33, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x50D141FC, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x50D296B3, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x50DA4867, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x50EBCEC5, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x50FD0CC6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5104833E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5112DC21, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5135EAE2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x513EB779, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x516B2412, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5184A320, SYS_NES_NTSC, 1, 64, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x51975D5B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x51BD8336, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x51BEE3EA, SYS_NES_NTSC, 1, 32, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x51C51C35, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x51CEAC29, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5204949E, SYS_NES_PAL, 4, 32, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x520631C5, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5229FCDD, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x522EE20F, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x52387646, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5248CAF3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x524BC479, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x52880295, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x52988835, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x529B621F, SYS_NES_NTSC, 1, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x529CA3C4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x52AB2D17, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x52AF5F2F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x52B58732, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x52E2B5E0, SYS_FAMICOM, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5307CF09, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x530BCCB4, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5318CDB9, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x532A27E6, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x53328FC4, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5337F73C, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x536E5200, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x538218B2, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x538CD2EA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x538FFC02, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5390EF61, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x53A9B53A, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x53A9E2BA, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x53FFA0D5, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x54346B3F, SYS_NES_NTSC, 4, 32, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5440811C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x544E4FB2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5477E8D4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x54C02733, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x54E1DF34, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x54E43C57, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x54E99165, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x54F93D92, SYS_NES_NTSC, 4, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x54FB2AE9, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x550DE399, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5515D92F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5519A326, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0x5529431F, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x55397DB3, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x553AD67C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x555042B3, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x55568F0D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x55761931, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x55773880, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5581D82D, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5581E835, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x558F7A7C, SYS_NES_NTSC, 4, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x55B4052B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x55CAE33E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x55DB7E2A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x562D3A94, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x563C2CC0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x565A4681, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x565AB57E, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x565B1BDB, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5674D1F3, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x56756615, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x567E1620, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x568999EA, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x56BC90E7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x56E0E8E6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x56F05853, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x57342FED, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5734EB9E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x573DFDFA, SYS_NES_PAL, 1, 64, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x574E5F8B, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x576A0DE8, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x57A125B0, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x57AC67AF, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x57B2EA2F, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x57C2AE4E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x57D162F1, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x57DD23D1, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x57E220D0, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x57E9B21C, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5816CCC5, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x583970A2, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x58507BC9, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x585BA83D, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x586A3277, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x588A31FE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x588E7492, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x58994EEB, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x58BBD04C, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x58C7DDAF, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x58C94F66, SYS_FAMICOM, 0, 32, 8, -1, 0, 2, 1, PPU_MIRROR_VERT, -1),
    ENTRY(0x59005CCE, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x59081961, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x59114E78, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x59280BEC, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x592854A1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5931BE01, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x59449E3B, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5983D32D, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5991B9D0, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x59977A46, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5A0454F3, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A18F611, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5A2248D0, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5A4F156D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A5A0CD9, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A5DAC15, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5A62AFC9, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A62F17F, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A6860F1, SYS_FAMICOM, 4, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A8B4DA8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5A9664D0, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5AB54795, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5ABBF861, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5AF2334D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5AF637A4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5B13E270, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5B4B6056, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5B5AB1F8, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5B6CA654, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5B837E8D, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5BC3F47D, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x5BC9D7A1, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5BCC67D0, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x5C123EF7, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5C5A1AB8, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5C61A993, SYS_NES_NTSC, 4, 64, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5C9063E0, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5CCA5D96, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5CCD20C9, SYS_NES_NTSC, 4, 512, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5CDB2823, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5CE55F5B, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5CF09A36, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5CF536F4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5CF6A82E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5D044347, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x5D0D3047, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5D105C10, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5D1301C5, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5D25774C, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5D2B1962, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5D40C08A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x5D4574E0, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5D4CAC4B, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5D901BFE, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5D99053D, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5DBD6099, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5DCE2EEA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5DD6ECB9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5DE61639, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5DEC84F8, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5DF5AB57, SYS_NES_NTSC, 1, 64, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5E1ADD91, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x5E24EEDA, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5E345B6D, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5E5D5963, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x5E767671, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x5E8C77DB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5E900522, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EA4DFE9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5EA7D410, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EAACE89, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EB8029C, SYS_NES_NTSC, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EB8E707, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5ED6F221, SYS_NES_NTSC, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EDEC8CD, SYS_NES_NTSC, 1, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x5EE6008E, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EEA106C, SYS_NES_NTSC, 1, 128, 112, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5EFBDED8, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x5F0BCE2A, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5F14DC48, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5F31C2BF, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x5F3B4C33, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5F3E5011, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5F51FCBF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5F559737, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x5FAB6BCE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5FD2AAB1, SYS_NES_NTSC, 4, 128, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x5FE82456, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x60037099, SYS_NES_NTSC, 4, 128, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x603AAA57, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6058C65D, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x605F5D51, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x607BD020, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x60925D08, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x60A3B803, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x60AA9AE0, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x60AD090A, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x60E563F1, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x60E63537, SYS_NES_NTSC, 1, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x60EA98A0, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x60EE83DA, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6104C630, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x61179BFA, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x61286D57, SYS_NES_NTSC, 1, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6150517C, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x616B55D1, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x619BEA12, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x61A852EA, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x61C28C5E, SYS_NES_NTSC, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x61D86167, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x622E054A, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x622F059D, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x623020FB, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x62377191, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x626ABD49, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6272C549, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x629EA430, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x62C67984, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x62E2E7FC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x62E5E029, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6328B44D, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63338C3C, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6339ABE6, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x63469396, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x63667A83, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x636923BB, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x637533A0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6377CB75, SYS_FAMICOM, 1, 128, 16, 0, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x637A7ACB, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x637BA508, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x63AEA200, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x63C4E122, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63D3AFF4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63DDD219, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63E0DF7A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63E992AC, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x63EE59F8, SYS_NES_NTSC, 1, 256, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x63FCC0DD, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6435C095, SYS_NES_NTSC, 1, 64, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6439F53A, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x644DFE2B, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x644E312B, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x64594DA3, SYS_NES_NTSC, 4, 32, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x64A02715, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x64B710D2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x64BB4540, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x64BBCB77, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x64BD6CDB, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x64C0FA3B, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x64C96F53, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x64D56316, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x64F19E5C, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x64FD3BA6, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x651488BF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6519CB3B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x654F4E90, SYS_NES_PAL, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x65518EAE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x655BC8FC, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x655EFEED, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x656196A6, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x65622692, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x65699715, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x656D4265, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x657F7875, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6599113A, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x659BAC67, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x65A8EC90, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x65B6AF68, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x65D1AB64, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x66066326, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x662B8C9C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x666BE5EC, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x668855D6, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x668D1715, SYS_NES_PAL, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x66A71D09, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x66DD04E1, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x66EBDB64, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x66ED9C00, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x66EF7B24, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x66F4D9F5, SYS_FAMICOM, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x66F6A39E, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6707C67A, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6720ABAC, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x673241B7, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x67555417, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x6772CA86, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x67751094, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x67755041, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x6776A977, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x67811DA6, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x67861A27, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x67A3C362, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x67CBC0A0, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x67D5C3F9, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x67F77118, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6800C5B3, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x681798A8, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x682EB854, SYS_NES_NTSC, 0, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x684AFCCD, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6866A989, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x687EBCD7, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x689971F9, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x68B7AAF2, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x68C62E50, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x68CF9B78, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x68D97836, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x68EC97CB, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x68F9B5F5, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x690AFE9F, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6912DE82, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6944A01A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x695515A2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69565F13, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69603DB7, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69635A6E, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x696D7839, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6997F5E1, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x699FA085, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69BCDB8B, SYS_FAMICOM, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69C1AB7F, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x69D07DDB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x69D88990, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x69FEECB2, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x6A10C17D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6A154B68, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x6A1F628A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x6A3E9E43, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6A457A43, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6A6A6100, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6A6B7239, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6A6FC14C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6A91F769, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6AA4574C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6AB38DFB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6ABAD366, SYS_NES_NTSC, 1, 256, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6AE69227, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6AE762AE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6AF0708D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6B53006A, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6B761858, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6B94FF3B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6BB6A0CE, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x6BC33D2F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x6BD0717A, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6C1AB645, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6C251132, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6C430897, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x6C6565A2, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6C70A17B, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6C80EE73, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6C940A59, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x6C9AD9E5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6CC687F0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6CCA1C1F, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6CD46979, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6CD9CC23, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6D4D0DDD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6D51DE39, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6D65CAC6, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x6DC4121F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6DCBAAFD, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6DCE4B23, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6DECD886, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6DFB1B97, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6E0EB43E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6E4697BF, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6E4DCFD2, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6E85D8DD, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6E9A0BD0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6E9E5890, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x6EAFF3DD, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6ED1EC0B, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x6ED31CCD, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6EE4BB0A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x6EE94D32, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6EEA1B10, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6EEC7836, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6F011C95, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6F10097D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6F27300B, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6F3C67D1, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x6F58B836, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6F790F9B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x6F8AF3E8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6F97C721, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6FB28AF7, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6FB349E2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6FD1BE10, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x6FD5A271, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x6FD69F34, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x7002FE8D, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x70080810, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x701B1ADF, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x703E1948, SYS_NES_NTSC, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x705BD7C3, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x70667F85, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7077B075, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7080D1F8, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x70860FCA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x708EA2BE, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x709B54B2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x709C9399, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x70A077E4, SYS_NES_NTSC, 4, 512, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x70A5485F, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x70B4A437, SYS_NES_NTSC, 4, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x70BB52D7, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x70CE3771, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x70F67AB7, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7107B1EE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x711896B8, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x711CCD04, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x71213AA1, SYS_NES_NTSC, 0, 8, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x71358C06, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7156CB4D, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x716C3FCE, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x7172F3D4, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x718B3BC6, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x718EB40A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x719571B3, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x71AD96BE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x71BF075F, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x71C01B19, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x71C9ED1E, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x71CAF097, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x71D8C6E9, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x721961A4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x721B5217, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x722F4E38, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x722FEB8E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x728BFA8D, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x728E7F04, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x72E229FE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x72F70C23, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x730E70AC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7314F5C9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7329118D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x73418721, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x73484E83, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x73620901, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x73720A25, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x73921674, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x739A1027, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x739BA800, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x73C7FCF4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x73D5F7D3, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x73E41AC7, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x73F7E5D8, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x73F84410, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7416903F, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x74189E12, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x74386F15, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x744A0721, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x744C93AE, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x74663267, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7474AC92, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x74EE0FFC, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x74F19C76, SYS_NES_NTSC, 3, 32, 32, 0, 2, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x750DC088, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x75255F88, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x752743EC, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x753768A6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x75378399, SYS_NES_NTSC, 4, 128, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x757EFB63, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x75901B18, SYS_FAMICOM, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x759418D2, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x75A7E399, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x75C3E7D4, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x75C94DE2, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x75E7F405, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x75FAC84A, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7600520D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x760DB6D9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7616AD8B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7638BDB3, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7653103A, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x768A1B6A, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x76A6A813, SYS_FAMICOM, 0, 8, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x76C161E3, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x76FDF02B, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7708B286, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x771C8855, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x771CE357, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x77274333, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x772A3892, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7747C866, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x77512388, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7751588D, SYS_NES_PAL, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x77833016, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x77BF8B23, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x77D59400, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x77DA46E1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x77DCBBA3, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x77F0F71D, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x780BC432, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x780F9F28, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x78211EBF, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7827B77F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x783146B2, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7840B18D, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x784272F2, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x78872BD7, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x78A40BD5, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x78A48B23, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x78C4460D, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x78C72C75, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x78C8E949, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x78CC796B, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x78E8CDE1, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x78EB1CFF, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7904427A, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x790B295B, SYS_NES_PAL, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x791138D9, SYS_NES_NTSC, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x79644224, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7967E98C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x79698B98, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7980C4F7, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x79818266, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7981C762, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x798EEB98, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x79B1EBC9, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x79D48F34, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x79F688BC, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x79FBA5A2, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7A018E1F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7A0E9034, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7A11D2C9, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7A1281CF, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x7A3A49ED, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7A3CA5B7, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7A3D7004, SYS_NES_NTSC, 4, 32, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7A9BE620, SYS_NES_PAL, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7AA02377, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7ABB83D5, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x7AC3E8A1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7AE0BF3C, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7AE5C002, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7B0A41B9, SYS_FAMICOM, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7B26BEA4, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7B44FB2A, SYS_FAMICOM, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7B4ED0BB, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x7B55D481, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7B72FBA4, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7B9ED6DC, SYS_NES_NTSC, 0, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BA3F8AE, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BAF8142, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7BCCAFBB, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BD8F902, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BF23B82, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BF8A890, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7BFCC141, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C108923, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C16F819, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C26958E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7C27AB86, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C3D2EA3, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7C42CB7B, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7C459689, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C4A72D8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C596E45, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7C6A3D51, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7C6F615F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7C7A0A73, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7CA7586A, SYS_NES_NTSC, 1, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7CDF51D5, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7CF5EFA9, SYS_NES_NTSC, 1, 128, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7CF6B30A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7CF90D81, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7D01D4E0, SYS_NES_NTSC, 1, 32, 16, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0x7D48D1EB, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7D55CF29, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7D563942, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7D5F149B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7D6B3BA2, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7D6C2065, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7D718B44, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x7DA77F11, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7DAAFBCB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7DCB4C18, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7DCBEA73, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7E053E64, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7E146C3E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7E26C7D0, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7E4BA78F, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7E57FBEC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x7E58DF89, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7E750B3A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7E9BCA05, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x7EC289BF, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7EC6F75B, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7EE02CA2, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7EE60C14, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x7EE625EB, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7F08D0D9, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7F3E2D74, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7F495283, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7F4CB1B4, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7F7FC751, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7F801368, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7F8B4B6D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7F8C7E03, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x7F8C8232, SYS_NES_NTSC, 1, 32, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x7F985452, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7FA191E7, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7FA2CC55, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x7FB3C5E0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x7FB74A43, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x7FEDC0D7, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x7FF76219, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x80250D64, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x802D0D61, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x803B9979, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x804F898A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x805F81BC, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x80796845, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x809067D7, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x8095AD30, SYS_NES_NTSC, 4, 32, 40, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x80FB7E6B, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8106E694, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x810B7AB9, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x810D0132, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x81210F63, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81241DEC, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81293104, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x812BED77, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x81348220, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81389607, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x816AD178, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x817431EC, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8185FFD0, SYS_NES_NTSC, 1, 128, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8192D2E7, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81A2CC4A, SYS_NES_NTSC, 4, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81A5EB65, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x81AF4AF9, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x81B2A3CD, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x821A98F4, SYS_NES_NTSC, 1, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x821F2F9F, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x821FEB7A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x822F17EB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x823AFD95, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x828F8F1F, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8293803A, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x82AFA828, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x82BE4724, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x82D7D62B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x82EEAE47, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x82FD0204, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x83000991, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x8308FED7, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x831E6E0E, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8324A464, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x833458EF, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x833C98CB, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x83431081, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x836685C4, SYS_NES_PAL, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8366CF72, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x836C4FA7, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x836FE2C2, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x837A3D8A, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x838BF76F, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x83C8EDF7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x83CB743F, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x83EA7B04, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x83EAF3B1, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x83FC38F8, SYS_NES_NTSC, 4, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x84148F73, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x841B69B6, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x841DE589, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x842A3FD9, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x8434B263, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x843FA4D8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x844F915C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x846876C7, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x846C9304, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x847D672D, SYS_NES_NTSC, 4, 128, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x848DC2A4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x84A5555A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x84BE00E9, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x84C00513, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x84C4A12E, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x84C61649, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x84D0E294, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x84F7FC31, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x84FEF8F5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x850090BC, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x851CEA10, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x851EB9BE, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8531C166, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8539196C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x853FEEA4, SYS_NES_PAL, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8550ADE9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8562DFC1, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x856E7600, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85714D60, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8575A0CB, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8593E5AD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x859C65E1, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85A6C0D5, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85B0336F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85BC0777, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x85BFFFEF, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x85C5953F, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85D02CD4, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85D79AB2, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x85DA9C47, SYS_NES_NTSC, 4, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85E0090B, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x85F12D37, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x86083FBC, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8608B73F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x860D29DF, SYS_NES_PAL, 1, 256, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x860DD08F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8650BE49, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x865F2A44, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8660371D, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x86670C93, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x86759C0F, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x86867830, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x869501CA, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x86964EDD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x869BCAF2, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x86A8DA8B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x86ACB36B, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x86AFBF17, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x86B0D1CF, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x86BE4746, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0x86C495C6, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x86CEFC12, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x86E02D65, SYS_NES_PAL, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x872DE7A2, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8752DCCB, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x87CE3F34, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x87F4FA66, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x88053D25, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x88062D9A, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x88338ED5, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x886B5BD3, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8889C564, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x889129CB, SYS_NES_NTSC, 4, 256, 256, 0, 0, 1, 1, PPU_MIRROR_HORI, 1),
    ENTRY(0x8897A8F1, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x88C30FDA, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x88E1A5F4, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x891B3FFC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8927FD4C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x895037BC, SYS_FAMICOM, 0, 32, 8, 0, 0, 2, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0x89550500, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x89567668, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x895821C5, SYS_NES_NTSC, 1, 128, 112, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x89821E2B, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x899213DC, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x89A45446, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x89D42098, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x89E085FE, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x89E6C1F1, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x89EC53C8, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8A02A8FD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A043CD6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A0C7337, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8A12A7D9, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8A2BA796, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A368744, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8A36D2B7, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A38AE20, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8A57208E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A5BC0D3, SYS_FAMICOM, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A640AEF, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A65E57C, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8A7D9467, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8A94B57F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8AB52A24, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8AD0F417, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8ADA3497, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8AEF5B7B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8AFA82C8, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8B241428, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8B2694BD, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8B3654CB, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8B4A2866, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8B4D2443, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8B605124, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8B7D3C75, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x8B7DA8B8, SYS_NES_NTSC, 1, 32, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8B8E405A, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8B9CB8F2, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8B9D3E9C, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BA75848, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8BAA5FF2, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BB76C06, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BB93AF8, SYS_NES_NTSC, 1, 64, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BBDFB16, SYS_NES_NTSC, 1, 32, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BC43536, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BCA5146, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BCB0993, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BCDE59A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8BD7FDF3, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BDD3D93, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8BF29CB6, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C0B332C, SYS_NES_NTSC, 1, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C23DBC4, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8C252AC4, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C4D59D6, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C5A784E, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C6631C8, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8C88536F, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8C8DEDB6, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8CACCA85, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D013C94, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8D26FDEA, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D3C33B3, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D5B77C0, SYS_FAMICOM, 1, 128, 128, 0, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D77E5E6, SYS_FAMICOM, 4, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D7CBF44, SYS_NES_NTSC, 4, 64, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D901FAD, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8D97155C, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8D9AD3BF, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x8DA0256F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DA4E539, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DA651D4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DA6667D, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DB31730, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DB43824, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DCC6F67, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8DCD9486, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DD0A0C4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8DD92725, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8DDB4A27, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8DEDEA07, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8E066CCB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8E0D9179, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8E2BD25C, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x8E373118, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8E7ABDFC, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8ECBC577, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8EE7C43E, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8EEF8B76, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8EFFF29B, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8F011713, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x8F055EAB, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8F197B0A, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x8F426CAB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8F4497EE, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x8F628D51, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8F75F3B0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8FA6E92C, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x8FDE3846, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x8FF31896, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x900CA825, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x900E3A23, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x90226E40, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x902E3168, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x902E5343, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x903AA8AA, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9044550E, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x905B93F6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x90600B85, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x906C65B8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x908505EE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x90893CF0, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x90963850, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x90B17835, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x90B1B309, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0x90D2E9F0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x90D68A43, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x90ECDADE, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x911B67FF, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x912989DC, SYS_FAMICOM, 0, 32, 8, 0, 0, 2, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0x91322665, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x915A53A7, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9164FE2E, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x917770D8, SYS_NES_NTSC, 4, 128, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x917D9262, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x91E2E863, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x92197173, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x92324D59, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x923523AF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9237B447, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x923F915B, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x924B1C86, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x924CDE0B, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x92547F1C, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9265F380, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x926848A1, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9273F18E, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x927C7A3A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9280687F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x92924548, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x929790DE, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x92C138E4, SYS_NES_NTSC, 1, 256, 64, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x92DD67EA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x92F04530, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x93146BB0, SYS_FAMICOM, 3, 32, 32, -1, 8, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x9334DE5B, SYS_NES_NTSC, 0, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x934DB14A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9369A2F8, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x938533F4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x93991433, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x93A2EEFB, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x93A7D26C, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x93B49582, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x942B1210, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x94347727, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9436C354, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9447458A, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x94476A70, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x945020B7, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x946A8E90, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x946F44C9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x94766E4C, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x948E0BD6, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x94C8C39C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x94CDBC32, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9505C2C4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9509F703, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x950A326F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x951AF0C1, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x952A9E77, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9561798D, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9568EB74, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x956E3D90, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x958E4BAE, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x95CE3B58, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x95D3BFFF, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x95E4E594, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x95EC8617, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x96087988, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x961ADCA7, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9622900E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9630A7E5, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x96314622, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9632C470, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x966730CF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x967011AD, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x969EF9E4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x96BA90B0, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x96E6C1CE, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x96F328FF, SYS_NES_NTSC, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x97116D42, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x972D08C5, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x972D2784, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9735D267, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x973DFED9, SYS_NES_NTSC, 3, 16, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9747AC09, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x974D0745, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x974E8840, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x976893D2, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9776BAF0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x978E19FC, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x979C5314, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x97B66BC0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x97B6CB19, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 4),
    ENTRY(0x97BC4585, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x97C77719, SYS_NES_NTSC, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x97D52C06, SYS_NES_PAL, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x97D83366, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x98087E4D, SYS_FAMICOM, 3, 32, 32, -1, 8, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x980BE936, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x980E06FD, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x982DFB38, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0x983948A5, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x988798A8, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x988AF9F1, SYS_NES_NTSC, 1, 16, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x988B446D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x988C290E, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x98977591, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x989C1019, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x98A97A59, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x98C7B4DA, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x98F71BB0, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x990985C0, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x992AF039, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x99432855, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x994BF21E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9960A919, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x99686DAD, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9976C419, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x998422FC, SYS_NES_PAL, 4, 256, 256, 0, 0, 1, 1, PPU_MIRROR_HORI, 1),
    ENTRY(0x999107A7, SYS_NES_NTSC, 4, 512, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9992F445, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x999577B6, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x999584A8, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x99A28276, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x99A62E47, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x99A9F57E, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0x99C88648, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x99D15A91, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x99D38676, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x99DDDB04, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9A135E82, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9A2DB086, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9A31304C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9A4BD541, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9A76C7B3, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9A808C3B, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9AACD75D, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9AC644F4, SYS_NES_PAL, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9ADB2AF7, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x9ADDC156, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9ADFC8F0, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9AEA064B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9B05B278, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B1D443D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9B208AB1, SYS_FAMICOM, 1, 32, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B3B1CF4, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B3C5124, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B4EAB9A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9B506A48, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B53F848, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B568CC4, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9B821A83, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BAC73EF, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BB66333, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BB8F450, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BD01DD7, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BD3F3C2, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BDCD892, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9BDE3267, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9C053F24, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C304DEC, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C3E8FC0, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C4589E3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C4B07D9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9C4C2B9C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C537919, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C58F4A6, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C596C2F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0x9C924719, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9C9F3571, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9CAABA9E, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CB104B0, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CBB0291, SYS_FAMICOM, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CD5128C, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CD7D385, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CDC9AFD, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9CE3374D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9CFA55E7, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D2EAC31, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9D34EDC5, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9D38F8F9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D45D8EC, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D779B08, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D976153, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D9A4A26, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9D9A89C4, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9DB91BDB, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9DDF9017, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9DF58E80, SYS_NES_PAL, 1, 256, 64, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E356267, SYS_FAMICOM, 1, 128, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E36080E, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E382EBF, SYS_NES_NTSC, 1, 64, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E4701CB, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9E4E9CC2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E6092A4, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9E66A66B, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9E777EA5, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9EA1DC76, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9EBDC94E, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9ECB9DCD, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9EEFB4B4, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9EF351DC, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9EFF96D2, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F01687D, SYS_NES_PAL, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F03B11F, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9F119033, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F2712DF, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F2EEF20, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9F30F2F1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F432594, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9F5138CB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F6C119C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F6CE171, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F7047D5, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9F7BF36F, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0x9F8336DB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9F8F200A, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0x9FA33CF6, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0x9FAE4D46, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9FB32923, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9FB8F842, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0x9FD35802, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0x9FD718FD, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0x9FE165F2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0x9FFE2F55, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0006B26, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0025AA1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA00687CF, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA0230D75, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA038AFF2, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA03A422B, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA0568E1D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA058219D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA07C1F81, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA08B4701, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA08D7CA9, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA0A095C4, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA0A5A0B9, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0AE2A2D, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA0B0B742, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0C31A57, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0DA7750, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0DF4B8F, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA0F99BB8, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA13F3D2C, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA15609EB, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA16128B8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA166548F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA16AB939, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xA1739321, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA189843D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA1A0C13F, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1A33B85, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1C036FC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1C0DA00, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1E99DB4, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1F87DC0, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA1F90826, SYS_NES_PAL, 1, 128, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA1FC238B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA1FF4E1D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA2131D17, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA2194CAD, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA222F5A0, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA22657FA, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA23B0970, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA23F0A27, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA2469526, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA25A750F, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA25E634B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA2AF25D0, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA2BD26DE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA2F713C0, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA31142FF, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA342A5FD, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA3759CB3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA38857EB, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA38DF799, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA39311CA, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA3952B0E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA39A8063, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA39A8F6E, SYS_NES_NTSC, 4, 64, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA3A74BCF, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA3BF2ADA, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA3C0D49F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA3EC6542, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA4062017, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA40A06B6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA418DE9D, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA42B731C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA438C05B, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA467AB46, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA46ACAA6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA46D7F02, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA485ABED, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA48D26C1, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA49B48B8, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA4BDCC1D, SYS_NES_PAL, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA4DCDF28, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA4DCF72E, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA4F15D7E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA547A6EC, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA558FB52, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA55FA397, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA56208A0, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA563F0E1, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xA58A8DA1, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA5E8D2CD, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA60CA3D6, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA60D8CC8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA60FBA51, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA6153536, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA6638CBA, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA6648353, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA66596D9, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA66A2DCE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA66D5150, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA671DA25, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA69A0B02, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA69A1F2A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA69F29FA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA6A725B8, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA6B3F7B3, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA6C4F97D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA6CC9530, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA6E02975, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA725B2D3, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA74325EF, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA7C6BD80, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA7C6C842, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA7D227EF, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA7D3635E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA7DE65E4, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA7E784ED, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA7EF8F80, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA80290A6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA80A0F01, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xA80FA181, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA81294B1, SYS_NES_NTSC, 4, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA84D71F2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA86A5318, SYS_NES_NTSC, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xA86B5732, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA8784932, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xA88C6388, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA88D8E19, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA8923256, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA8B0DA56, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA8C659ED, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA8D93537, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA8DBB450, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA8E39EC6, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xA8ED1000, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA8F4B45E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA8F4D99E, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xA9068D17, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA91E5266, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA9217EA2, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA93527E2, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xA9415562, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA94591B0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9660690, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9685216, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA97567A4, SYS_NES_PAL, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9842027, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xA99016C6, SYS_NES_PAL, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9AC708B, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9AE836E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9BBF44F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9C07FF3, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xA9C69118, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA20F73D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA2F7D91, SYS_NES_NTSC, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xAA4318AE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA488EC3, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA4997C1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA588D49, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAA6BB985, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAA74A4D8, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAA939381, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAA98E50A, SYS_NES_NTSC, 4, 256, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAAA985D7, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAAC2E75E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAAC75B3A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAAEA1D27, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAAED295C, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xAAF49344, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAAF9AAD2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAB2006B4, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAB2AC325, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAB2FA8BC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAB41445E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAB47A50E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAB671224, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAB7DD6E8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xABAA6F78, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xABBF7217, SYS_FAMICOM, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xABDE0FC7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xABFF6BD4, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAC136F2D, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAC3E5677, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAC4F4E9F, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xAC609320, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAC8DCDEA, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAC92E9E0, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xACA145D8, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xACB8FE86, SYS_FAMICOM, 0, 32, 8, -1, 0, 2, 1, PPU_MIRROR_VERT, -1),
    ENTRY(0xACD4E5BE, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xACEC652E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xACECF26D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAD0394F0, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAD12A34F, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAD1381DF, SYS_NES_NTSC, 0, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAD1DB0DE, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAD2A324B, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAD9DDCEA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xADA40FB2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xADB5D0B3, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xADB810F8, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAE0119B3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE128FAC, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAE280E20, SYS_FAMICOM, 4, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE43E9BD, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAE4DD2E9, SYS_NES_NTSC, 4, 128, 96, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE52DECE, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAE5C3D94, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE64CA77, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAE7DF77F, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE8666B4, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAE97627C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAE9F33D0, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAEB2D754, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAEC82F8A, SYS_NES_NTSC, 1, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAEC8D250, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAEF464CE, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAF05F37E, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xAF28C35C, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xAF4010EA, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAF4A01FF, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xAF5676DE, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAF65AA84, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAF69375E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAF6B5B85, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xAF950ABC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xAFB46DD6, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xAFC32114, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAFDCBD24, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xAFE03802, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0081A18, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB04BA659, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB04C8201, SYS_NES_NTSC, 4, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB06A657F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0716CC2, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB071B0D4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0874760, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0CD000F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0CFCE26, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB0D6590F, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xB0EBF3DB, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB1250D0C, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB134D713, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB13F00D4, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB14E668E, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xB14EA4D2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB15653BD, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB1612FE6, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB166DAC9, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xB1723338, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB174B680, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB17574F3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB1857F3B, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0xB18CD78E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB19CBC98, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB1ADEBBB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB1B16B8A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB1C937C8, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB1C964A8, SYS_NES_NTSC, 4, 64, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB2249A9A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB22C41CD, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB23508FF, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xB2530AFC, SYS_FAMICOM, 0, 32, 8, 0, 0, 4, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0xB25C00AB, SYS_NES_NTSC, 1, 64, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB2781C19, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB28D8BE3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB2B87669, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB2E67A9F, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB2EF7F4B, SYS_NES_PAL, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB30599A1, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB30BCE64, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB331CF68, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB352EC45, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB3769A51, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB3783F2A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB3974D6C, SYS_NES_PAL, 1, 256, 64, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB39A3F5B, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB3BE2F71, SYS_FAMICOM, 3, 32, 32, 0, 2, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0xB3C30BEA, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB3D74C0D, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB3D917B2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB400172A, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB4113F3C, SYS_FAMICOM, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4241FCC, SYS_NES_NTSC, 1, 256, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB459EDC4, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB47569E2, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4801882, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4912D58, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4BADF56, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB4C81ADB, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4CDF95F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4E44ADB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4E4879E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB4E6DD24, SYS_NES_NTSC, 1, 32, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB4EFC8CC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB4FD9489, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB4FF91E7, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5162486, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB5165FE2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB54BAEBE, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5576820, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5A3461A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5D28EA2, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB5D98039, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5E24324, SYS_FAMICOM, 4, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5E392E2, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5F7E661, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB5FC2388, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB624C4D8, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB629D555, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB64078F3, SYS_NES_PAL, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB655C53A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB6661BDA, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB668C7FC, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB67D16F6, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB683A856, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB68F9814, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB69F7C0F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB6B5C372, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB6BF5137, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB6D2D300, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB70129F4, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB73E0914, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB7456A6A, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB75E2A01, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB7773A07, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB77E7B27, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB780521C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB786AB95, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB79C320D, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB79F5883, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xB7BC47A3, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB7D69A6D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB7F39933, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB80192B7, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB807446E, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xB811C054, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB81E574D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB834EB30, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB84035A7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB843EB84, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB84A73CC, SYS_NES_NTSC, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB8535CA3, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB8637E90, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB8747ABF, SYS_FAMICOM, 1, 256, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xB87AB35A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB88866EC, SYS_NES_NTSC, 4, 256, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB8B9ACA3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB90C56BE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xB918580C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB9582F60, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB96F8321, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB976219A, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB9762DA8, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB97BFDD7, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xB9AA4EEB, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB9AB06AA, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB9C20634, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xB9CF171F, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xB9DC755E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xB9FD16E1, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xBA1BEFD1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA322865, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA392DA2, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBA3A28AC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBA4CCAC0, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA58ED29, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA6CA54A, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA766EC6, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA8BDB77, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBA96C270, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xBAAAE9E8, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xBAACF521, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBABA0D94, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBAD36C17, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBAD43FD6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBAEBA201, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBAF657B2, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBB0F2A16, SYS_NES_NTSC, 1, 64, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBB1B892A, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBB435255, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBB4569FA, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBB473A41, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xBB6D7949, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBBA545BB, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBBA56C07, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBBB710D9, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBBED6E6E, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xBBFE23F4, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC06543C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBC25A18B, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC53885D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC571CA7, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC5DFDE8, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC63D3FB, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC7364BB, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC7485B5, SYS_NES_PAL, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC7ECBB8, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC7FEDB9, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBC9BFFCB, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBCACBBF4, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBCC91AB3, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBCCFEF1C, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBCD77B6F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBCE77871, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBCF68611, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBD1A6751, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xBD339E75, SYS_NES_PAL, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBD4AE813, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBD50F230, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBD79514D, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBD9D0E85, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBDA183BB, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBDC124E5, SYS_FAMICOM, 4, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBDE93999, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBDF9BA9B, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBE003042, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBE0E93C3, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBE1A8FCB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBE250388, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBE25460F, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBE387AF0, SYS_NES_NTSC, 3, 16, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xBE3BF3B3, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBE8A744D, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xBE95B219, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBE9EE1EC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBEB15855, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBEB30478, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBED47813, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBED50E23, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBEDECC17, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xBEE1C0D9, SYS_NES_NTSC, 4, 128, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBEE30C5F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF044D72, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF0C485D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xBF250AF2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF3635CF, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBF4F4BA6, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF6418AA, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xBF700470, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF78E8C1, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF7F54B4, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF888B75, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF93112A, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBF94797A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBFAD7E0F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xBFAFFB62, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBFBFD25D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xBFF1D847, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0103592, SYS_NES_PAL, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC042B605, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC05A365B, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC05A63B2, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC060ED0A, SYS_FAMICOM, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC076D66F, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC09227A0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0A78DB1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0B23520, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC0BACDD7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0BFE9D1, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0EDEDD0, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC0F1B98A, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0F251EA, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC0FB91AC, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xC115A022, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1324BF4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1391218, SYS_NES_NTSC, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1711414, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1739923, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1925634, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1BA8BB9, SYS_FAMICOM, 4, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1C3636B, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1D7AB1D, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1DF7A99, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1E91D3F, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC1EEA751, SYS_NES_NTSC, 1, 256, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC1F41743, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC22BC87B, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC22C23AB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC22F3E9F, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC22FF1D8, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC23025CD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC247A23D, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC24F5FE4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC2525C98, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC256D5D3, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC2595759, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC26262F6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC267D861, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC29558FE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC2B40597, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC2CFD9D9, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xC2EF3422, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC2FAA42C, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC30848D3, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC30C9EC9, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC313EF54, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC32E9672, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC3463A3D, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC376EAC6, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC37F225C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC388DDD4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC390E3C8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC39743EE, SYS_NES_NTSC, 4, 64, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC3A0A3E0, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC3AACD94, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC3B2E39E, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC3C7A568, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xC3CCC493, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC3D4BF28, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC3DE7C69, SYS_FAMICOM, 1, 256, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC3F3A4A0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC42E648A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC44D4FAA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC46969DF, SYS_NES_PAL, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC46EDA12, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC471E42D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC47A42AE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC48363B4, SYS_FAMICOM, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC48DDB52, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC49FCAB4, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xC4A02712, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC4B6ED3C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC4BC85A2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC4C3949A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC4E1886F, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC4E81924, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC4FEE54C, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xC527C297, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xC528ED56, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC53CF1D0, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC5657C12, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC58EEA57, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xC596AD7B, SYS_NES_NTSC, 1, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC5B0B1AB, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC5CFE54E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC5DFAB68, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC5E352DE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC5FB1766, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xC6000085, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xC616BAD5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC6182024, SYS_NES_NTSC, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC6224026, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC67865A2, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC6B5D7E0, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xC6C2EDB5, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC6DD7E69, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC6F5D0C0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC70409AB, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC7086951, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC7197FB1, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xC7642467, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC7673DDA, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC769BB34, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC76AADF4, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC7BCC981, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC7D62AF0, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC7DF2515, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC7ED0348, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC7F0C457, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8228B54, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8337611, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC83A89DA, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC86FE729, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC88B205B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC8B5D39D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8BD1908, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xC8D69902, SYS_NES_NTSC, 4, 128, 88, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8EBD977, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8EDC97E, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC8F203F9, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC915A79F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC9187B43, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC92B814B, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC93FEFF4, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xC9484BB3, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC9556B36, SYS_FAMICOM, 1, 512, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC973699D, SYS_NES_NTSC, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC99B690A, SYS_NES_PAL, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xC9EDF585, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xC9EE15A7, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xC9FB3EC4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA033B3A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCA2BD63D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA4B67D6, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCA503F32, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA594ACE, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA5EDBFC, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA6571EC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCA730971, SYS_FAMICOM, 4, 512, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCA8204C4, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 1),
    ENTRY(0xCA96AD0E, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCAA17AB5, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCB04726D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCB0A3AF4, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCB0A76B1, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCB17D41E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCB182F80, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCB32E243, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCB4D23A6, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xCB5ACB49, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCB8F9AB7, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCBAD8B09, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xCBD9B687, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCBE29C42, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCBFB6DE5, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC3148F6, SYS_NES_NTSC, 2, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xCC3544B0, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC37094C, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC3D6457, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC553FC4, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC6CA4DC, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC7A4DCA, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCC8A8652, SYS_FAMICOM, 2, 256, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xCCAF543A, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCCBC9909, SYS_NES_NTSC, 4, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCCD18661, SYS_NES_NTSC, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCCF35C02, SYS_FAMICOM, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCD10DCE2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCD7A2FD7, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCD883CDC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCDC641FC, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCDEE5934, SYS_NES_NTSC, 4, 128, 88, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCDF27B7C, SYS_NES_NTSC, 3, 16, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCE00022D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE06F2D4, SYS_FAMICOM, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE083927, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE228874, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE2450C0, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCE67507A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE77B4BE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCE94F92F, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xCEB1FD42, SYS_NES_NTSC, 4, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCEBD2A31, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCEC3E585, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCED05FC0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCEE5857B, SYS_FAMICOM, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF26363D, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF26A149, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCF322BB3, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCF38242F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCF3C1F9D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCF3CB261, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF40B1C5, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF4483AF, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCF4487A2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF4DBDBE, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF5F8AF0, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF6CD965, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCF6D0D7A, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xCF701DA4, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF7CA9BD, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xCF849F72, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF992E34, SYS_NES_NTSC, 4, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCF9CF7A2, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCFAE9DFA, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCFD29C93, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xCFD8D4A5, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xCFE02ADA, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD01C81D9, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD029F841, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD038F796, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD04A40E6, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0xD054FFB0, SYS_NES_NTSC, 4, 256, 256, 0, 0, 1, 1, PPU_MIRROR_HORI, 1),
    ENTRY(0xD074653D, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD08AEC51, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD09B74DC, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD0A9F4E1, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD0CC5EC8, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD0D0C932, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD0DF525E, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD0DF726E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD0E96F6B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD0F70E36, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD141DE0D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD152FB02, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD153CAF6, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD161888B, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD1653FC7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD175B0CB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD17B76DA, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD18E6BE3, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD195DFDC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD19DCB2B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD1B91F24, SYS_NES_NTSC, 0, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD1E50064, SYS_FAMICOM, 1, 128, 0, 8, 0, 32, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD1EA84C3, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD1F7DF3A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD1FC0ED6, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD1FE2138, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD2121F97, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xD2524629, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD2574720, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD273B409, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD27B9D50, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD29DB3C7, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD29EAF12, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD2BC86F3, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD308D52C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD31DC910, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD31EB7BB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD353D351, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD364F816, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD3A10B38, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD3BFF72E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD3CDD97A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD3D5E6B8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD3EC98AA, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD3FD2BC2, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD40CC6F5, SYS_NES_NTSC, 1, 512, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD445F698, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD44B412E, SYS_NES_PAL, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD4611B79, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xD4689E42, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD46B3C2D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD47164E2, SYS_NES_NTSC, 4, 32, 56, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD49073F3, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD49342CC, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD498456A, SYS_NES_NTSC, 0, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD49DCA84, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD4C7F0C3, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xD4D9E21A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD4E4B154, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD4EF08A8, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD534C98E, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD568563F, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD56EF1E3, SYS_NES_NTSC, 4, 64, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD5941AA9, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD5C588DF, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD5C64257, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD5ED8AC0, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xD6190C63, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD62BC37E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD630EE8F, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD63B30F5, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD679627A, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xD67FD6A6, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD68A6F33, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD6AD4E9D, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD6BBD8BA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD6DA2A1E, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xD6EFAB8D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD6F7383E, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD6FE9826, SYS_FAMICOM, 1, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7077D96, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7215873, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD72560E1, SYS_NES_PAL, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD738C059, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD73AA04C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD73F6974, SYS_NES_NTSC, 1, 256, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7458274, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xD745D7CB, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD74B2719, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD769973B, SYS_NES_NTSC, 1, 256, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7794AFC, SYS_NES_NTSC, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD78BFB28, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xD78C3026, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD7B35F7D, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xD7CB398F, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7CD7E8E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD7E29C03, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD7F6320C, SYS_NES_NTSC, 1, 128, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD821A1C6, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xD8230D0E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD84AD16C, SYS_NES_PAL, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD8578BFD, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD858033D, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xD889FAA9, SYS_NES_NTSC, 0, 16, 8, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD898A900, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD89E5A67, SYS_FAMICOM, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xD8ABD78E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD8D96A47, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD8EA7672, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD8EE7669, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD8EFF0DF, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD8F651E2, SYS_FAMICOM, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD903B9F2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9084936, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD91104F1, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD923EB5B, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9240981, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD9261FEE, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9323EE6, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9420CCF, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD996AB4E, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD99A8804, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xD9B885FC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xD9BB572C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9C093B1, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9CE842C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9EBFC0D, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9F0749F, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9F1E47C, SYS_FAMICOM, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xD9F45BE9, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDA690D17, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDA6D73E1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDA8E4AF4, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDA8F65AE, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDAAB873B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDAB84A9C, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDAC46396, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xDAD34EE6, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDAD88CC5, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDADB8A8F, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDADBE638, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDAE467A8, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xDAEE19F2, SYS_NES_NTSC, 1, 256, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDAF9D7E3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB02C7F6, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB15AAE8, SYS_NES_NTSC, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB196068, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDB1D03E5, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDB22DCD8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDB233C11, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB2D4F9D, SYS_NES_NTSC, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB479677, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB564628, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB747F71, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB7F07BE, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDB9DCF89, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDBB06A25, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDBC6E234, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDBD6FBE1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDBECE74F, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDBF90772, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xDC02F095, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC1E07D2, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC45A886, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC4DA5D4, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xDC4DC667, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC529482, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC5959D2, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDC75732F, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDCB6B0DA, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDCB7C0A1, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDCD8D6F4, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDCEC4A59, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDD1D4355, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDD3115DB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDD518261, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDD7B06B5, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDD7BAD02, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDD7C8785, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xDDA62852, SYS_NES_NTSC, 1, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDDC6D9C9, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDDD90C39, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDDED013E, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE0C29A9, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE25B90F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDE395EFD, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDE581355, SYS_FAMICOM, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xDE6A3FF9, SYS_NES_NTSC, 4, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE7E4629, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE84354A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE8A95DF, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDE8FD935, SYS_NES_NTSC, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDEB21C9E, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDECCAA54, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDEE05A23, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF01DA1E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xDF2B95BB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF3776C6, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF3E45D2, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF43E073, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF4EDC13, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xDF64963B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF67DAA1, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDF6D0CE8, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFA111F1, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFB8B983, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xDFC0CE21, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFD1A7A0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFD4E833, SYS_NES_NTSC, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFD70E27, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xDFEB7E98, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xDFEFE8CD, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE019B4D8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE02133AC, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE043C6A5, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE04F341F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0604F76, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE074FB3E, SYS_NES_NTSC, 1, 128, 112, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE08C8A60, SYS_FAMICOM, 4, 512, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE095C3F2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0AB06D8, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE0AC6242, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE0B6B7BB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE0B73FC2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0BA29E8, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE0CBC2BA, SYS_FAMICOM, 1, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0FF82B1, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0FFECCD, SYS_NES_NTSC, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE0FFFBD2, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE106FE8C, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE116447F, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE145B441, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE147F61C, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE149E0B2, SYS_NES_NTSC, 1, 32, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE14F0A3F, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE15C973D, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE168E5A1, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE1789032, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE18120C3, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE1879278, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE18CD9AA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE19293A2, SYS_FAMICOM, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE19EE99C, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE1B260DA, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE1C03EB6, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE1C41D7C, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE1C59D94, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE211B93A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE21A4FCB, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2281986, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2302407, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE2313813, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE24483B1, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2482419, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xE24DF353, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE257A25B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE271190E, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE292AA10, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE2A79A57, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2B19CCB, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE2B43A68, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE2BE7014, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2C4EDCE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE2F5FBFA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE2F7968B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE3027EBE, SYS_NES_PAL, 1, 128, 32, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE305202E, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE30B2BCF, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE3158E17, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xE317B30A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE326E0F5, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE333FFA1, SYS_FAMICOM, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE334716F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE353969F, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE3620259, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE37A39AB, SYS_NES_PAL, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE37F82CC, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xE387C77F, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE3907336, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE39ECF54, SYS_NES_NTSC, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE3AC75B8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE3C5BB3D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE3E2C3BF, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE3F3F6AE, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xE402B134, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE41B440F, SYS_NES_NTSC, 3, 16, 16, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xE429F0D3, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4312D20, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE43FCC70, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE44001D8, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE46A05C3, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE46AEE21, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4776A2B, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE47E9FA7, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE492D45A, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4A6E151, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE4A7D436, SYS_FAMICOM, 4, 512, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4BC40AD, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4C37A04, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE4E3D2ED, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4E7C62D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE4E874C7, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE50A9130, SYS_NES_NTSC, 1, 64, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE52225C8, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE52C9CD2, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE53F7A55, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE54138A9, SYS_NES_PAL, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE542E3CF, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE548385B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE557307F, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE56693DA, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE56AA5E8, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE575687C, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE57E5384, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE583EC5E, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xE5901A99, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE592F53A, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE5A8401B, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE5D11921, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xE5EA0EBE, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE5FCC4C1, SYS_NES_PAL, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xE616FF0A, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE63D9193, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6402758, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE66AD6B8, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE66BDDCF, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE67E5A01, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE681B300, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6857563, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6A477B2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE6B30BB3, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6C9029E, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6F08E93, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE6F7D3FB, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE6FADC3F, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE71D034E, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE71DB268, SYS_NES_NTSC, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE73AE060, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE7467FA7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE74A91BB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE74AA15A, SYS_FAMICOM, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE77E063B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE783DE86, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE78A394C, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7C981A2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7C9D022, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE7D2C49D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7D4AF5D, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7D6B718, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE7DA8A04, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7DDFEE3, SYS_FAMICOM, 4, 256, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7EAD93B, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE7EB2689, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE8000BF7, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE801F662, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xE81C71E9, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE840FD21, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE854C385, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE85B4D3D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE87EA65C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE8829001, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xE8A11BD7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE8AC8A3A, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE8AF6FF5, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE8BAA782, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE8F57BCF, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xE9023072, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE911BCC4, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE917380B, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9176129, SYS_FAMICOM, 4, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE943EC4D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE949EF8A, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE94D5181, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xE94E883D, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9530055, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE95454FC, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE95E51E0, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE97F2F5D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE98AB943, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9A13751, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE9A151CB, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9A6C211, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9AD2163, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xE9C387EC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9D352EB, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9EDBA24, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xE9F8EF15, SYS_NES_PAL, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xE9FB30EB, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEA2511A4, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEA27B477, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 3),
    ENTRY(0xEA31CCD3, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEA39CD0F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEA4EB69E, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEA7BA0A9, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEA89963F, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEA90F3E2, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xEAB002AE, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEAB93CFB, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEAC38105, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEAF7ED72, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB15169E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB465156, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEB61133B, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xEB637549, SYS_NES_NTSC, 4, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB756DC7, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB764567, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEB803610, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB97DCDC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEB9960EE, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEBB5E666, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEBCF8419, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEBCFE7C5, SYS_NES_NTSC, 1, 64, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEBD0644D, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEBE3DCB4, SYS_NES_NTSC, 1, 64, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEBF01E65, SYS_NES_NTSC, 4, 256, 256, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEBFCC1F7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEC0517C4, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEC0FC2DE, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xEC106744, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEC259856, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEC45682C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEC50DA84, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEC57ED46, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEC6BFDF8, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEC7C2070, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEC8A884F, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEC93FE27, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xECBF33CE, SYS_FAMICOM, 4, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xECCD4089, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xED09FAF0, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xED3402D2, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xED3FA60E, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xED4D696F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xED77B453, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xED7F5555, SYS_NES_PAL, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEDA38049, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEDB662C5, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEDC3662B, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEDDCC468, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEDE708B9, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEE1CAD03, SYS_NES_NTSC, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEE219A49, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xEE21F263, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEE31C528, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEE63ACCA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEE6892EB, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEE7E61DE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEE921D8E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEEE0C7F8, SYS_NES_PAL, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xEEE6314E, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEEE7584A, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEF318802, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEF5106EF, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEF6C5FAC, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEF8B2822, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEF9859E4, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEFB09075, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEFB0D32F, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEFB2B7E8, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEFB3B017, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xEFB4344B, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xEFCB70D7, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xEFCF375D, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xEFF3ECB5, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF00584B6, SYS_NES_NTSC, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF009DDD2, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF00E9E91, SYS_NES_NTSC, 0, 32, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF02CF867, SYS_NES_NTSC, 0, 32, 8, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF03E6D72, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF053AC5F, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF0666B3C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF07C5B64, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF08E8EF0, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF0B1B568, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF0C198FF, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF0D3F511, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF0E89EFA, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xF0E9971B, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF0E9B221, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF0F14C4C, SYS_NES_NTSC, 3, 32, 16, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF10BD835, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF110BE46, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF149BD71, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF161A5D8, SYS_FAMICOM, 4, 512, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF17486DF, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF181C021, SYS_NES_NTSC, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF184EB2D, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF18C1CAF, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF19A11AF, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF19D0BA8, SYS_NES_NTSC, 0, 32, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF1C76AED, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF1FED9B8, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF2096D9C, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF249075D, SYS_NES_NTSC, 4, 32, 40, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF2594374, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF278E465, SYS_NES_NTSC, 3, 16, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF27D2FB5, SYS_NES_NTSC, 1, 128, 0, 8, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF2830B14, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF283CF58, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 1),
    ENTRY(0xF2B44332, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF2F66DFE, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF2FC8212, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF304F1B9, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF31D36A3, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF31DCC15, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF32748A1, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF32FAE0C, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF3623561, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF37BEFD5, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF37EABA7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF3808245, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF3821B6C, SYS_NES_NTSC, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF3ED2AEE, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF3F1269D, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF41092D8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF42B0DBD, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF450DB3A, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF4615036, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF471827D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF49A1856, SYS_NES_PAL, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF4B70BFE, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF4DD5BA5, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF4DE2E65, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF4DFDB14, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF4E5DF0E, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF4E7A58C, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF500383F, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF527CD98, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF532F09A, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF54482B8, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF54B34BD, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF56135C0, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF561F601, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF568A7A4, SYS_FAMICOM, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF57DEAD7, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF58E6A16, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF59CFC3D, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF5A1B8FB, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF5B2AFCA, SYS_NES_PAL, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF5C90AAC, SYS_NES_NTSC, 1, 128, 32, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF5E62944, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF5F435B1, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF5F5AA5D, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xF6035030, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF6139EE9, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF6334554, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_FOUR, 0),
    ENTRY(0xF64CB545, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF651398D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF66542BA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF665FE1F, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF66EC512, SYS_FAMICOM, 4, 128, 64, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF6751D3D, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF6898A59, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF6AB12A2, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF6B9799C, SYS_NES_NTSC, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF6CC7A99, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF6E2BD6E, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xF714FAE3, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF71AB1B0, SYS_NES_NTSC, 4, 64, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF71E7EDD, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF738D6F9, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF74DFC91, SYS_NES_NTSC, 1, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF7606810, SYS_FAMICOM, 0, 32, 8, 0, 0, 2, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0xF760F1CB, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF7893859, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF79A75D7, SYS_NES_NTSC, 4, 256, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF7A14E41, SYS_NES_NTSC, 2, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF7B852E4, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF7CF24FB, SYS_NES_NTSC, 4, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF7D20181, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF7D8766D, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF7DB8B5C, SYS_FAMICOM, 0, 32, 8, 0, 0, 2, 1, PPU_MIRROR_VERT, 0),
    ENTRY(0xF7E07B83, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF80B49C7, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF83E0D2D, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF85E264D, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF863D5BB, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF865EC8D, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xF866A1CA, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF885D931, SYS_FAMICOM, 1, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF89300FB, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF8A713BE, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF8C1A690, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF8D04AA0, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xF8D53171, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF8FA4EF2, SYS_NES_NTSC, 2, 64, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF905F8CC, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xF919795D, SYS_NES_PAL, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF927FA43, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF92BE7F2, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF9443A53, SYS_FAMICOM, 3, 32, 16, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xF96D07C8, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF989296C, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xF99525B7, SYS_FAMICOM, 3, 32, 32, -1, 0, 0, 0, PPU_MIRROR_HORI, -1),
    ENTRY(0xF99E37EB, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF9A53E72, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF9B75C39, SYS_NES_NTSC, 1, 256, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xF9BC6AED, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xF9FC0700, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFA014BA1, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFA08CCBF, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFA0A70C5, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFA12003D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFA2A8A8B, SYS_FAMICOM, 4, 128, 128, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFA43146B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFA434E09, SYS_NES_NTSC, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFA6D4281, SYS_FAMICOM, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFA704C86, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFA73D3A2, SYS_NES_PAL, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFA74F656, SYS_NES_PAL, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFA78DBF7, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFA7E02FA, SYS_FAMICOM, 3, 32, 32, 0, 2, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFA7EE642, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFAE31288, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFAF45918, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFB1C0551, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB20A47D, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB270B96, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFB2CC161, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB3C0671, SYS_NES_NTSC, 1, 64, 16, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB69743A, SYS_FAMICOM, 1, 256, 0, 8, 8, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB77099E, SYS_NES_NTSC, 1, 128, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB8A9B80, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB9496CC, SYS_NES_NTSC, 4, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFB98D46E, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFBD48274, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFBDD0F1B, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFC00A282, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFC201C46, SYS_FAMICOM, 2, 128, -1, 8, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xFC2DA286, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFC2F9B2D, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFC2FB9D0, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFC3236D1, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFC3E5C86, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFC5026EE, SYS_NES_PAL, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFC5783A7, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFCA9BA6D, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFCB13110, SYS_FAMICOM, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFCB5CB1E, SYS_FAMICOM, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFCD772EB, SYS_NES_PAL, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFCDACA80, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFCE408A4, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFCE71311, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFCEBCC5F, SYS_NES_NTSC, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFCEDB11A, SYS_NES_NTSC, 4, 256, 256, 0, 0, 1, 1, PPU_MIRROR_HORI, 1),
    ENTRY(0xFCF19A0C, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFCF7AB2E, SYS_NES_NTSC, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD0BB368, SYS_NES_NTSC, 4, 64, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD21F54D, SYS_NES_PAL, 1, 256, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD45E9C1, SYS_FAMICOM, 1, 128, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD5D51BE, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFD5F2D07, SYS_NES_NTSC, 4, 64, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD7E9A7E, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFD8D6C75, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFDB8AA9A, SYS_FAMICOM, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFDD89C45, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xFDDF2135, SYS_FAMICOM, 4, 256, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFDE14CCE, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFDE1C7ED, SYS_NES_NTSC, 1, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFDF4569B, SYS_NES_NTSC, 1, 32, 32, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xFDF63E2D, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFDFF80D5, SYS_NES_PAL, 1, 32, 16, 0, 0, 0, 0, PPU_MIRROR_HORI, 5),
    ENTRY(0xFE08D602, SYS_NES_PAL, 1, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE18E6B6, SYS_FAMICOM, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFE2FC8B2, SYS_NES_NTSC, 4, 256, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE335482, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE364BE5, SYS_FAMICOM, 1, 256, 0, 8, 0, 8, 1, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE4ED42B, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE731297, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE822F1A, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE84FCAC, SYS_NES_NTSC, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE907015, SYS_NES_PAL, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFE99BBED, SYS_FAMICOM, 4, 128, 128, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFE9FE4DA, SYS_NES_NTSC, 3, 32, 32, 0, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFEA1CB5D, SYS_FAMICOM, 0, 16, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xFEAB08F1, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_HORI, 2),
    ENTRY(0xFEBA99D4, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFEBF5DC1, SYS_FAMICOM, 0, 32, 8, -1, 0, 0, 0, PPU_MIRROR_VERT, -1),
    ENTRY(0xFF033DC2, SYS_NES_NTSC, 0, 16, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFF1CEFAA, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFF24D794, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFF29E7EB, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFF2AAE8A, SYS_NES_NTSC, 4, 128, 128, 0, 8, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFF53D73E, SYS_NES_NTSC, 2, 128, 0, 8, 0, 0, 0, PPU_MIRROR_VERT, 2),
    ENTRY(0xFFB3E74A, SYS_NES_NTSC, 4, 128, 256, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFFC055A7, SYS_NES_NTSC, 0, 32, 8, 0, 0, 0, 0, PPU_MIRROR_VERT, 0),
    ENTRY(0xFFD9DB04, SYS_FAMICOM, 0, 16, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFFDB9179, SYS_NES_PAL, 4, 32, 8, 0, 0, 0, 0, PPU_MIRROR_HORI, 0),
    ENTRY(0xFFE8507E, SYS_FAMICOM, 4, 128, 256, 0, 0, 8, 1, PPU_MIRROR_HORI, 0),

    ENTRY(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0),
};

#undef ENTRY
#undef BANK



static rom_t rom;

/* Save battery-backed RAM */
void rom_savesram(const char *filename)
{
   if (!rom.battery || rom.prg_ram_banks < 1)
   {
      MESSAGE_ERROR("ROM: Game has no battery-backed SRAM!\n");
      return;
   }
   FILE *fp = fopen(filename, "wb");
   if (fp)
   {
      fwrite(rom.prg_ram, ROM_PRG_BANK_SIZE, rom.prg_ram_banks, fp);
      fclose(fp);
      MESSAGE_INFO("ROM: Wrote battery RAM to %s.\n", filename);
   }
}

/* Load battery-backed RAM from disk */
void rom_loadsram(const char *filename)
{
   if (!rom.battery || rom.prg_ram_banks < 1)
   {
      MESSAGE_ERROR("ROM: Game has no battery-backed SRAM!\n");
      return;
   }
   FILE *fp = fopen(filename, "rb");
   if (fp)
   {
      fread(rom.prg_ram, ROM_PRG_BANK_SIZE, rom.prg_ram_banks, fp);
      fclose(fp);
      MESSAGE_INFO("ROM: Read battery RAM from %s.\n", filename);
   }
}

/* Load a ROM from a memory buffer */
rom_t *rom_loadmem(uint8 *data, size_t size)
{
   if (!data || size < 16)
      return NULL;

   rom = (rom_t) {
      .type = ROM_TYPE_INVALID,
      .mapper_number = 0,
      .mirroring = PPU_MIRROR_HORI,
      .system = SYS_UNKNOWN,
      .data_ptr = data,
      .data_len = size,
   };

   if (!memcmp(data, ROM_NES_MAGIC, 4))
   {
      inesheader_t *header = (inesheader_t *)data;

      MESSAGE_INFO("ROM: Found iNES file of size %d.\n", (int)size);

      rom.type = ROM_TYPE_INES;
      rom.mapper_number = ((header->mapper_hinybble & 0xF0) | (header->rom_type >> 4));
      // https://wiki.nesdev.com/w/index.php/INES
      // A general rule of thumb: if the last 4 bytes are not all zero, and the header is
      // not marked for NES 2.0 format, an emulator should either mask off the upper 4 bits
      // of the mapper number or simply refuse to load the ROM.
      if (header->reserved2 != 0)
         rom.mapper_number &= 0x0F;
      rom.battery = (header->rom_type & ROM_FLAG_BATTERY);
      rom.fourscreen = (header->rom_type & ROM_FLAG_FOURSCREEN);
      rom.vertical = (header->rom_type & ROM_FLAG_VERTICAL);
      rom.trainer = (header->rom_type & ROM_FLAG_TRAINER) ? data + 0x10 : NULL;
      rom.prg_rom_banks = header->prg_banks * 2;
      rom.chr_rom_banks = header->chr_banks;
      rom.prg_ram_banks = 1; // 8KB. Not specified by iNES
      rom.chr_ram_banks = 1; // 8KB. Not specified by iNES

      if (rom.fourscreen)
         rom.mirroring = PPU_MIRROR_FOUR;
      else if (rom.vertical)
         rom.mirroring = PPU_MIRROR_VERT;

      size_t data_offset = rom.trainer ? 0x210 : 0x010;

      rom.checksum = CRC32(0, rom.data_ptr + data_offset, rom.data_len - data_offset);

      const db_game_t *entry = games_database;
      while (entry->crc && entry->crc != rom.checksum)
         entry++;

      if (entry->crc && entry->crc == rom.checksum)
      {
         MESSAGE_INFO("ROM: Game found in database.\n");

         rom.system = entry->system;

         if (entry->mapper != rom.mapper_number)
         {
            MESSAGE_WARN("ROM: mapper mismatch! (DB: %d, ROM: %d)\n", entry->mapper, rom.mapper_number);
            rom.mapper_number = entry->mapper;
         }

         if (entry->mirror != rom.mirroring)
         {
            MESSAGE_WARN("ROM: mirroring mismatch! (DB: %d, ROM: %d)\n", entry->mirror, rom.mirroring);
            rom.mirroring = entry->mirror;
         }

         if (entry->prg_rom != rom.prg_rom_banks)
         {
            MESSAGE_WARN("ROM: prg_rom_banks mismatch! (DB: %d, ROM: %d)\n", entry->prg_rom, rom.prg_rom_banks);
            // rom.prg_rom_banks = entry->prg_rom;
         }

         if (entry->prg_ram != rom.prg_ram_banks)
         {
            MESSAGE_WARN("ROM: prg_ram_banks mismatch! (DB: %d, ROM: %d)\n", entry->prg_ram, rom.prg_ram_banks);
            // rom.prg_ram_banks = entry->prg_ram;
         }

         if (entry->chr_rom > -1 && entry->chr_rom != rom.chr_rom_banks)
         {
            MESSAGE_WARN("ROM: chr_rom_banks mismatch! (DB: %d, ROM: %d)\n", entry->chr_rom, rom.chr_rom_banks);
            // rom.chr_rom_banks = entry->chr_rom;
         }

         if (entry->chr_ram > -1 && entry->chr_ram != rom.chr_ram_banks)
         {
            MESSAGE_WARN("ROM: chr_ram_banks mismatch! (DB: %d, ROM: %d)\n", entry->chr_ram, rom.chr_ram_banks);
            // rom.chr_ram_banks = entry->chr_ram;
         }
      }
      else
      {
         MESSAGE_INFO("ROM: Game not found in database.\n");
      }

      size_t expected_size = data_offset + (rom.prg_rom_banks * ROM_PRG_BANK_SIZE) + (rom.chr_rom_banks * ROM_CHR_BANK_SIZE);
      if (size < expected_size)
      {
         MESSAGE_ERROR("ROM: Expected rom size to be at least %d bytes, got %d.\n", expected_size, size);
         // return NULL;
      }

      rom.prg_rom = data + data_offset;
      if (rom.chr_rom_banks > 0)
         rom.chr_rom = data + data_offset + (rom.prg_rom_banks * ROM_PRG_BANK_SIZE);
   }
   else if (!memcmp(data, ROM_FDS_MAGIC, 4) || !memcmp(data, ROM_FDS_RAW_MAGIC, 15))
   {
      MESSAGE_INFO("ROM: Found FDS file of size %d.\n", (int)size);

      rom.type = ROM_TYPE_FDS;
      rom.mapper_number = 20;
      rom.system = SYS_FAMICOM;
      rom.battery = true;
      rom.prg_ram_banks = 4; // The FDS adapter contains 32KB to store game program
      rom.chr_ram_banks = 1; // The FDS adapter contains 8KB
      rom.prg_rom_banks = 1; // This will contain the FDS BIOS
      rom.checksum = CRC32(0, rom.data_ptr, rom.data_len);
   }
   else if (!memcmp(data, ROM_NSF_MAGIC, 5))
   {
      MESSAGE_INFO("ROM: Found NSF file of size %d.\n", (int)size);

      rom.type = ROM_TYPE_NSF;
      rom.mapper_number = 31;
      rom.prg_ram_banks = 1; // Some songs may need it. I store a bootstrap program there at the moment
      rom.chr_ram_banks = 1; // Not used but some code might assume it will be present...
      rom.prg_rom_banks = 4; // This is actually PRG-RAM but some of our code assumes PRG-ROM to be present...
      rom.checksum = CRC32(0, rom.data_ptr, rom.data_len);
   }
   else
   {
      MESSAGE_ERROR("ROM: File is not a valid NES image!\n");
      return NULL;
   }

   MESSAGE_INFO("ROM: CRC32:  %08X\n", rom.checksum);
   MESSAGE_INFO("ROM: Mapper: %d, PRG:%dK, CHR:%dK, Flags: %c%c%c%c\n",
               rom.mapper_number,
               rom.prg_rom_banks * 8, rom.chr_rom_banks * 8,
               (rom.vertical) ? 'V' : 'H',
               (rom.battery) ? 'B' : '-',
               (rom.trainer) ? 'T' : '-',
               (rom.fourscreen) ? '4' : '-');

   rom.prg_ram = (uint8*)malloc(rom.prg_ram_banks * ROM_PRG_BANK_SIZE);
   rom.chr_ram = (uint8*)malloc(rom.chr_ram_banks * ROM_CHR_BANK_SIZE);
   if (!rom.prg_rom)
   {
      rom.prg_rom = (uint8*)malloc(rom.prg_rom_banks * ROM_PRG_BANK_SIZE);
      rom.free_prg_rom = true;
   }

   if (!rom.prg_ram || !rom.chr_ram || !rom.prg_rom)
   {
      MESSAGE_ERROR("ROM: Memory allocation failed!\n");
      rom_free();
      return NULL;
   }

   return &rom;
}

/* Load a ROM from file */
rom_t *rom_loadfile(const char *filename)
{
   uint8 *data = NULL;
   long size = 0;
   FILE *fp;

   if (!filename)
      return NULL;

   if ((fp = fopen(filename, "rb")))
   {
      MESSAGE_INFO("ROM: Loading file '%s'\n", filename);

      fseek(fp, 0, SEEK_END);
      size = ftell(fp);
      fseek(fp, 0, SEEK_SET);

      if (size < 16 || size > 0x200000)
      {
         MESSAGE_ERROR("ROM: File size error\n");
      }
      else if ((data = (uint8*)malloc(size)) == NULL)
      {
         MESSAGE_ERROR("ROM: Memory allocation failed\n");
      }
      else if (fread(data, size, 1, fp) != 1)
      {
         MESSAGE_ERROR("ROM: Read error\n");
         free(data);
         data = NULL;
      }
      fclose(fp);
   }

   // Just in case. Will ne a NO-OP if nothing is loaded
   rom_free();

   if (rom_loadmem(data, size) == NULL)
   {
      MESSAGE_ERROR("ROM: Load error\n");
      free(data);
      return NULL;
   }

   if (rom.system == SYS_UNKNOWN)
   {
      if (strstr(filename, "(E)")
         || strstr(filename, "(Europe)")
         || strstr(filename, "(A)")
         || strstr(filename, "(Australia)"))
         rom.system = SYS_NES_PAL;
   }
   rom.free_data_ptr = true;
   rom.filename = strdup(filename);
   return &rom;
}

/* Free a ROM */
void rom_free(void)
{
   if (rom.type != ROM_TYPE_INVALID)
   {
      if (rom.free_data_ptr)
         free(rom.data_ptr);
      if (rom.free_prg_rom)
         free(rom.prg_rom);
      if (rom.free_chr_rom)
         free(rom.chr_rom);
      if (rom.free_trainer)
         free(rom.trainer);
      free(rom.prg_ram);
      free(rom.chr_ram);
      free(rom.filename);
   }
   memset(&rom, 0, sizeof(rom_t));
}


// Nofrendo: state.c
/*
** Nofrendo (c) 1998-2000 Matthew Conte (matt@conte.com)
**
**
** This program is free software; you can redistribute it and/or
** modify it under the terms of version 2 of the GNU Library General
** Public License as published by the Free Software Foundation.
**
** This program is distributed in the hope that it will be useful,
** but WITHOUT ANY WARRANTY; without even the implied warranty of
** MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
** Library General Public License for more details.  To obtain a
** copy of the GNU Library General Public License, write to the Free
** Software Foundation, Inc., 675 Mass Ave, Cambridge, MA 02139, USA.
**
** Any permitted reproduction of these routines, in whole or in part,
** must bear this legend.
**
**
** nes/state.c: Save state support
**
*/



/**
 * Save file format:
 *
 * The file has an 8 byte header followed by a series of blocks.
 * Integer values are big endian.
 *
 *    Header format:
 *       magic (4 bytes), always "SNSS"
 *       block count (4 bytes), int32be
 *
 *    Block format:
 *       name (4 bytes)
 *       block version (4 bytes), int32be
 *       block length (4 bytes), int32be
 *       data ("block length" bytes)
 *
 * In actuality, most blocks have a fixed size and all are at version 1.
 * - BASR: 6449 bytes
 * - INFO: 256 bytes
 * - SOUN: 22 bytes
 * - SRAM: prg-ram + 1 bytes
 * - VRAM: chr-ram bytes
 * - MPRD: 152 bytes
 */

typedef struct
{
   uint8  magic[4];
   uint32 blocks;
} header_t;

typedef struct
{
   uint8  name[4];
   uint32 version;
   uint32 length;
   uint8  data[];
} block_t;

#define _fread(buffer, size) {                       \
   if (fread(buffer, size, 1, file) != 1)            \
   {                                                 \
      MESSAGE_ERROR("state_load: fread failed.\n");  \
      goto _error;                                   \
   }                                                 \
}

#define _fwrite(buffer, size) {                      \
   if (fwrite(buffer, size, 1, file) != 1)           \
   {                                                 \
      MESSAGE_ERROR("state_save: fwrite failed.\n"); \
      goto _error;                                   \
   }                                                 \
}

#ifndef IS_BIG_ENDIAN
   static inline uint16 swap16(uint16 x)
   {
      return (x << 8) | (x >> 8);
   }

   static inline uint32 swap32(uint32 x)
   {
      return ((x>>24)&0xff) | ((x<<8)&0xff0000) | ((x>>8)&0xff00) | ((x<<24)&0xff000000);
   }
#else
   #define swap16(x) (x)
   #define swap32(x) (x)
#endif


static bool memory_zone_dirty(const void *ptr, size_t size)
{
   const auto *bytes = static_cast<const uint8 *>(ptr);
   for (size_t pos = 0; pos < size; ++pos)
      if (bytes[pos] != 0)
         return true;

   return false;
}


int state_save(const char* fn)
{
   uint32 numberOfBlocks = 0;
   uint8 buffer[600] = {0};
   nes_t *machine = nes_getptr();
   FILE *file;

   if (!(file = fopen(fn, "wb")))
   {
       MESSAGE_ERROR("state_save: file '%s' could not be opened.\n", fn);
       return -1; //goto _error;
   }

   MESSAGE_INFO("state_save: file '%s' opened.\n", fn);

   _fwrite("SNSS\x00\x00\x00\x05", 8);


   /****************************************************/

   MESSAGE_INFO("  - Saving base block\n");

   buffer[0] = machine->cpu->a_reg;
   buffer[1] = machine->cpu->x_reg;
   buffer[2] = machine->cpu->y_reg;
   buffer[3] = machine->cpu->p_reg;
   buffer[4] = machine->cpu->s_reg;
   buffer[5] = machine->cpu->pc_reg / 256;
   buffer[6] = machine->cpu->pc_reg % 256;
   buffer[7] = machine->ppu->ctrl0;
   buffer[8] = machine->ppu->ctrl1;

   _fwrite("BASR\x00\x00\x00\x01\x00\x00\x19\x31", 12);
   _fwrite(&buffer, 9);
   _fwrite(machine->mem->ram, 0x800);
   _fwrite(machine->ppu->oam, 0x100);
   _fwrite(machine->ppu->nametab, 0x1000);

   /* Mask off priority color bits */
   for (int i = 0; i < 32; i++)
      buffer[i] = machine->ppu->palette[i] & 0x3F;

   buffer[32] = machine->ppu->nt_map[0];
   buffer[33] = machine->ppu->nt_map[1];
   buffer[34] = machine->ppu->nt_map[2];
   buffer[35] = machine->ppu->nt_map[3];
   buffer[36] = machine->ppu->vaddr / 256;
   buffer[37] = machine->ppu->vaddr % 256;
   buffer[38] = machine->ppu->oam_addr;
   buffer[39] = machine->ppu->tile_xofs;

   _fwrite(&buffer, 40);
   numberOfBlocks++;


   /****************************************************/

   MESSAGE_INFO("  - Saving info block\n");

   _fwrite("INFO\x00\x00\x00\x01\x00\x00\x01\x00", 12);
   _fwrite(&buffer, 0x100);
   numberOfBlocks++;


   /****************************************************/

   MESSAGE_INFO("  - Saving sound block\n");

   buffer[0x00] = machine->apu->rectangle[0].regs[0];
   buffer[0x01] = machine->apu->rectangle[0].regs[1];
   buffer[0x02] = machine->apu->rectangle[0].regs[2];
   buffer[0x03] = machine->apu->rectangle[0].regs[3];
   buffer[0x04] = machine->apu->rectangle[1].regs[0];
   buffer[0x05] = machine->apu->rectangle[1].regs[1];
   buffer[0x06] = machine->apu->rectangle[1].regs[2];
   buffer[0x07] = machine->apu->rectangle[1].regs[3];
   buffer[0x08] = machine->apu->triangle.regs[0];
   buffer[0x0A] = machine->apu->triangle.regs[1];
   buffer[0x0B] = machine->apu->triangle.regs[2];
   buffer[0X0C] = machine->apu->noise.regs[0];
   buffer[0X0E] = machine->apu->noise.regs[1];
   buffer[0x0F] = machine->apu->noise.regs[2];
   buffer[0x10] = machine->apu->dmc.regs[0];
   buffer[0x11] = machine->apu->dmc.regs[1];
   buffer[0x12] = machine->apu->dmc.regs[2];
   buffer[0x13] = machine->apu->dmc.regs[3];
   buffer[0x15] = machine->apu->control_reg;

   _fwrite("SOUN\x00\x00\x00\x01\x00\x00\x00\x16", 12);
   _fwrite(&buffer, 0x16);
   numberOfBlocks++;


   /****************************************************/

   if (memory_zone_dirty(machine->cart->chr_ram, 0x2000 * machine->cart->chr_ram_banks))
   {
      MESSAGE_INFO("  - Saving VRAM block\n");

      _fwrite("VRAM\x00\x00\x00\x01\x00\x00\x20\x00", 12);
      _fwrite(machine->cart->chr_ram, 0x2000 * machine->cart->chr_ram_banks);
      numberOfBlocks++;
   }


   /****************************************************/

   if (memory_zone_dirty(machine->cart->prg_ram, 0x2000 * machine->cart->prg_ram_banks))
   {
      MESSAGE_INFO("  - Saving SRAM block\n");

      // Byte 0 = SRAM enabled (unused)
      // Length is always $2001
      _fwrite("SRAM\x00\x00\x00\x01\x00\x00\x20\x01\x01", 13);
      _fwrite(machine->cart->prg_ram, 0x2000 * machine->cart->prg_ram_banks);
      numberOfBlocks++;
   }


   /****************************************************/

   if (machine->mapper->number > 0)
   {
      MESSAGE_INFO("  - Saving mapper block\n");

      memset(buffer, 0, sizeof(buffer));

      for (int i = 0; i < 4; i++)
      {
         uint16 temp = (mem_getpage((i + 4) * 4) - machine->cart->prg_rom) >> 13;
         temp = swap16(temp);
         buffer[(i * 2) + 0] = ((uint8 *) &temp)[0];
         buffer[(i * 2) + 1] = ((uint8 *) &temp)[1];
      }

      for (int i = 0; i < 8; i++)
      {
         uint16 temp = (machine->cart->chr_rom_banks) ? ((ppu_getpage(i) - machine->cart->chr_rom) >> 10) : (i);
         temp = swap16(temp);
         buffer[8 + (i * 2) + 0] = ((uint8 *) &temp)[0];
         buffer[8 + (i * 2) + 1] = ((uint8 *) &temp)[1];
      }

      if (machine->mapper->get_state)
      {
         machine->mapper->get_state(buffer + 0x18);
      }

      _fwrite("MPRD\x00\x00\x00\x01\x00\x00\x02\x18", 12);
      _fwrite(&buffer, 0x218);
      numberOfBlocks++;
   }


   /****************************************************/

   // Update number of blocks
   fseek(file, 4, SEEK_SET);
   numberOfBlocks = swap32(numberOfBlocks);
   _fwrite(&numberOfBlocks, 4);

   fclose(file);

   MESSAGE_INFO("state_save: Game saved!\n");

   return 0;

_error:
   MESSAGE_ERROR("state_save: Save failed!\n");
   fclose(file);
   return -1;
}


int state_load(const char* fn)
{
   uint8 buffer[600] = {0};

   nes_t *machine = nes_getptr();
   uint32 numberOfBlocks, nextBlock;
   long fileSize;
   FILE *file;

   if (!(file = fopen(fn, "rb")))
   {
       MESSAGE_ERROR("state_load: file '%s' could not be opened.\n", fn);
       return -1; //goto _error;
  }

   _fread(buffer, 8);

   if (memcmp(buffer, "SNSS", 4) != 0)
   {
      MESSAGE_ERROR("state_load: file '%s' is not a save file.\n", fn);
      goto _error;
   }

   numberOfBlocks = swap32(*((uint32*)&buffer[4]));
   nextBlock = 8;
   if (numberOfBlocks < 3 || numberOfBlocks > 6) goto _error;
   if (fseek(file, 0, SEEK_END) != 0) goto _error;
   fileSize = ftell(file);
   if (fileSize < 8 || fileSize > 32768) goto _error;

   MESSAGE_INFO("state_load: file '%s' opened, blocks=%u.\n", fn, numberOfBlocks);

   for (uint32 blk = 0; blk < numberOfBlocks; blk++)
   {
      if (nextBlock + 12 > (uint32)fileSize || fseek(file, nextBlock, SEEK_SET) != 0) goto _error;
      _fread(buffer, 12);

      uint32 blockVersion = swap32(*((uint32*)&buffer[4]));
      uint32 blockLength = swap32(*((uint32*)&buffer[8]));

      UNUSED(blockVersion);

      if (blockLength > (uint32)fileSize - nextBlock - 12) goto _error;
      nextBlock += 12 + blockLength;

      /****************************************************/

      if (memcmp(buffer, "BASR", 4) == 0)
      {
         if (blockLength != 0x1931) goto _error;
         MESSAGE_INFO("  - Found base block (%u bytes)\n", blockLength);

         _fread(buffer, 9);

         machine->cpu->a_reg = buffer[0x0];
         machine->cpu->x_reg = buffer[0x1];
         machine->cpu->y_reg = buffer[0x2];
         machine->cpu->p_reg = buffer[0x3];
         machine->cpu->s_reg = buffer[0x4];
         machine->cpu->pc_reg = ((uint16)buffer[5] << 8) | buffer[6];
         machine->ppu->ctrl0 = buffer[0x7];
         machine->ppu->ctrl1 = buffer[0x8];

         _fread(machine->mem->ram, 0x800);
         _fread(machine->ppu->oam, 0x100);
         _fread(machine->ppu->nametab, 0x1000);
         _fread(machine->ppu->palette, 0x20);

         /* TODO: argh, this is to handle nofrendo's filthy sprite priority method */
         for (int i = 0; i < 8; i++)
            machine->ppu->palette[i << 2] = machine->ppu->palette[0] | 0x80; // BG_TRANS;

         _fread(buffer, 8);

         machine->ppu->vaddr = swap16(*((uint16*)&buffer[0x4]));
         machine->ppu->oam_addr = buffer[0x6];
         machine->ppu->tile_xofs = buffer[0x7] & 7;

         /* do some extra handling */
         machine->ppu->flipflop = 0;
         machine->ppu->strikeflag = false;

         ppu_setnametable(0, buffer[0]);
         ppu_setnametable(1, buffer[1]);
         ppu_setnametable(2, buffer[2]);
         ppu_setnametable(3, buffer[3]);

         ppu_write(PPU_CTRL0, machine->ppu->ctrl0);
         ppu_write(PPU_CTRL1, machine->ppu->ctrl1);
         ppu_write(PPU_VADDR, machine->ppu->vaddr >> 8);
         ppu_write(PPU_VADDR, machine->ppu->vaddr & 0xFF);
      }


      /****************************************************/

      else if (memcmp(buffer, "VRAM", 4) == 0)
      {
         MESSAGE_INFO("  - Found VRAM block (%u bytes)\n", blockLength);

         if (blockLength != machine->cart->chr_ram_banks * ROM_CHR_BANK_SIZE)
         {
            MESSAGE_ERROR("Invalid block size!\n");
            continue;
         }

         _fread(machine->cart->chr_ram, blockLength);
      }


      /****************************************************/

      else if (memcmp(buffer, "SRAM", 4) == 0)
      {
         MESSAGE_INFO("  - Found SRAM block (%u bytes)\n", blockLength);

         if (blockLength != 1 + machine->cart->prg_ram_banks * ROM_PRG_BANK_SIZE)
         {
            MESSAGE_ERROR("Invalid block size!\n");
            continue;
         }

         _fread(buffer, 1); // SRAM enabled (always true)
         _fread(machine->cart->prg_ram, blockLength - 1);
      }


      /****************************************************/

      else if (memcmp(buffer, "MPRD", 4) == 0)
      {
         if (blockLength != 0x218) goto _error;
         MESSAGE_INFO("  - Found mapper block (%u bytes)\n", blockLength);

         _fread(buffer, MIN(blockLength, sizeof(buffer)));

         for (int i = 0; i < 4; i++)
            mmc_bankprg(8, 0x8000 + (i * 0x2000), swap16(((uint16*)buffer)[i]), PRG_ROM);

         if (machine->cart->chr_rom_banks)
         {
            for (int i = 0; i < 8; i++)
               mmc_bankchr(1, i * 0x400, swap16(((uint16*)buffer)[4 + i]), CHR_ROM);
         }
         else if (machine->cart->chr_ram)
         {
            for (int i = 0; i < 8; i++)
               mmc_bankchr(1, i * 0x400, i, CHR_RAM);
         }

         if (machine->mapper->set_state)
            machine->mapper->set_state(buffer + 0x18);
      }


      /****************************************************/

      else if (memcmp(buffer, "SOUN", 4) == 0)
      {
         if (blockLength != 0x16) goto _error;
         MESSAGE_INFO("  - Found sound block (%u bytes)\n", blockLength);

         _fread(buffer, 0x16);

         apu_reset();

         for (int i = 0; i < 0x16; i++)
            apu_write(0x4000 + i, buffer[i]);
      }


      /****************************************************/

      else if (memcmp(buffer, "INFO", 4) == 0)
      {
         if (blockLength != 0x100) goto _error;
         MESSAGE_INFO("  - Found info block (%u bytes)\n", blockLength);

         _fread(buffer, 0x100);

         // We don't currently do anything with it, it's just to help report bugs to me :)
      }


      /****************************************************/

      else
      {
         MESSAGE_ERROR("Found unknown block type!\n");
      }
   }

   /* close file, we're done */
   fclose(file);

   MESSAGE_INFO("state_load: Game restored\n");

   return 0;

_error:
   MESSAGE_ERROR("state_load: Load failed!\n");
   fclose(file);
   return -1;
}


#undef MIN
#undef MAX
SPIClass screenBus(HSPI);
Adafruit_ST7789 lcd(&screenBus,15,2,-1);
constexpr uint16_t TFT_WHITE=0xffff;
void center(const char* s,int x,int y,int){lcd.setCursor(x-6*strlen(s),y);lcd.print(s);}
XPT2046_Touchscreen touch(33);
int page=0, lastScan=-99;
uint32_t started=0, shown=~0u;
bool running=false;
void button(int x,int y,int w,int h,const char* text,uint16_t color){
  lcd.fillRoundRect(x,y,w,h,12,color);
  lcd.setTextColor(TFT_WHITE,color);
  if(w==216){lcd.setCursor(x+(w-6*strlen(text))/2,y+(h-8)/2);lcd.print(text);}else center(text,x+w/2,y+h/2-8,1);
}
Preferences prefs;
int brightness=100;
bool quickPanel=false;
void applyBrightness(){analogWrite(21,map(brightness,0,100,0,255));}
void brightnessPanel(){
 lcd.fillRoundRect(6,18,228,98,8,0x2104);
 lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x2104);
 lcd.setCursor(17,30);lcd.printf("Brightness: %d%%",brightness);
 button(16,59,97,42,"-",0x235B);button(126,59,97,42,"+",0x235B);
}
struct Calibration { int ax,ay,bx,by; } cal{200,240,3900,3850}, trial;
int stage=0, hits=0, gx=0, gy=0, offset=0, count=0;
String files[6], status, cardInfo, binInfo;
bool more=false, folders[6];
String directory="/";
int previewFrom=4;
String sdPath(const String& name){return directory+(directory=="/"?"":"/")+name;}
JPEGDEC jpeg;
PNG png;
int ix,iy;
void touchBus(){ SPI.begin(25,39,32,33); }
bool mountCard(uint32_t speed=4000000){ SPI.end(); SPI.begin(18,19,23,5); if(SD.begin(5,SPI,speed))return true; SD.end(); digitalWrite(5,HIGH); if(speed>4000000 && SD.begin(5,SPI,4000000))return true; SD.end(); digitalWrite(5,HIGH); delay(20); return SD.begin(5,SPI,400000); }
void closeCard(){ SD.end(); digitalWrite(5,HIGH); SPI.end(); touchBus(); }
bool image(String name){ name.toLowerCase(); return name.endsWith(".png")||name.endsWith(".jpg")||name.endsWith(".jpeg"); }
void listCard(){
  count=0; more=false; cardInfo=binInfo=""; status="SD error: check FAT16/FAT32";
  if(mountCard()){
    auto type=SD.cardType();
    cardInfo=type==CARD_MMC?"MMC":type==CARD_SD?"SDSC":type==CARD_SDHC?"SDHC/SDXC":"Unknown card";
    cardInfo+=" / "; cardInfo+=String((unsigned long)(SD.cardSize() >> 20)); cardInfo+=" MiB";
    File root=SD.open(directory.c_str()); int skip=offset;
    status=root&&root.isDirectory()?(page==16?"No NES or Game Boy ROMs here":"No files"):"Cannot open SD folder";
    for(File f=root.openNextFile();f;f=root.openNextFile()){
      if(!f.isDirectory()){String ext=f.name();ext.toLowerCase();if(ext.endsWith(".snss")||ext.endsWith(".snss.tmp")||ext.endsWith(".snss.bak"))continue;}
      if(page==16 && !f.isDirectory()){String ext=f.name();ext.toLowerCase();if(!ext.endsWith(".nes")&&!ext.endsWith(".gb")&&!ext.endsWith(".gbc"))continue;}
      if(page==4 && !f.isDirectory() && !image(f.name())) continue;
      if(skip){--skip;continue;}
      if(count==6){more=true;break;}
      folders[count]=f.isDirectory(); String name=f.name(); files[count++]=name.substring(name.lastIndexOf('/')+1);
    }
    root.close(); if(count) status="";
  }
  closeCard();
}
int sourceW,sourceH,outW,outH;
String wallpaper, previewPath;
bool previewOK=false;
void scaledRow(const uint16_t* pixels,int x,int y,int width){
  int dy=(y*outH+sourceH-1)/sourceH;
  if(dy>=outH || dy*sourceH/outH!=y)return;
  int first=(x*outW+sourceW-1)/sourceW;
  int end=min(outW,((x+width)*outW+sourceW-1)/sourceW);
  if(outW==sourceW){if(width)lcd.drawRGBBitmap(ix+x,iy+dy,pixels,width,1);return;}
  uint16_t row[240];
  for(int j=first;j<end;j++)row[j-first]=pixels[j*sourceW/outW-x];
  if(end>first)lcd.drawRGBBitmap(ix+first,iy+dy,row,end-first,1);
}
constexpr uint32_t mediaRenderTargetUs=70000;
static uint32_t jpgRenderUs=0;
static uint32_t aviSlowFrames=0;
static constexpr uint32_t aviRenderTargetUs=33100;
int jpegDraw(JPEGDRAW *d){
  if(outW==sourceW && outH==sourceH){lcd.startWrite();lcd.setAddrWindow(ix+d->x,iy+d->y,d->iWidth,d->iHeight);lcd.writePixels(d->pPixels,uint32_t(d->iWidth)*d->iHeight);lcd.endWrite();return 1;}
  const int x0=(d->x*outW+sourceW-1)/sourceW;
  const int x1=min(outW,((d->x+d->iWidth)*outW+sourceW-1)/sourceW);
  const int y0=(d->y*outH+sourceH-1)/sourceH;
  const int y1=min(outH,((d->y+d->iHeight)*outH+sourceH-1)/sourceH);
  const int w=x1-x0;
  if(w<=0 || y1<=y0)return 1;
  uint16_t pixels[240*4];
  uint16_t columns[240];
  for(int x=0;x<w;x++)columns[x]=(x0+x)*sourceW/outW-d->x;
  lcd.startWrite();
  lcd.setAddrWindow(ix+x0,iy+y0,w,y1-y0);
  for(int y=y0;y<y1;){
    const int n=min(4,y1-y);
    for(int r=0;r<n;r++){
      const uint16_t* row=d->pPixels+((y+r)*sourceH/outH-d->y)*d->iWidth;
      for(int x=0;x<w;x++)pixels[r*w+x]=row[columns[x]];
    }
    lcd.writePixels(pixels,n*w);
    y+=n;
  }
  lcd.endWrite();
  return 1;
}
static uint16_t* pngRow;
int pngDraw(PNGDRAW *d){png.getLineAsRGB565(d,pngRow,PNG_RGB565_LITTLE_ENDIAN,0xffffffff);scaledRow(pngRow,0,d->y,d->iWidth);return 1;}
bool fitImage(int w,int h,int top,int height){
  if(w<1||h<1||w>16384||h>16384)return false;
  sourceW=w;sourceH=h;
  float scale=min(1.0f,min(240.0f/w,float(height)/h));
  outW=max(1,int(w*scale));outH=max(1,int(h*scale));
  ix=(240-outW)/2;iy=top+(height-outH)/2;
  return true;
}
File imageFile;
void* imageOpen(const char* path,int32_t* size){
  imageFile=SD.open(path);
  if(!imageFile || !imageFile.size() || imageFile.size()>INT32_MAX){imageFile.close();return nullptr;}
  *size=imageFile.size();return &imageFile;
}
void imageClose(void*){imageFile.close();}
template<typename T> int32_t imageRead(T*,uint8_t* buf,int32_t len){return imageFile.read(buf,len);}
template<typename T> int32_t imageSeek(T*,int32_t pos){return pos>=0 && imageFile.seek(pos)?pos:-1;}
String renderImage(const String& path,int top,int height){
  const uint32_t started=micros();
  jpgRenderUs=0;
  String status="Read failed";
  if(mountCard(16000000)){
    String name=path;
    name.toLowerCase();
    if(name.endsWith(".png")){
      status="Invalid PNG";
      if(png.open(path.c_str(),imageOpen,imageClose,imageRead<PNGFILE>,imageSeek<PNGFILE>,pngDraw)==PNG_SUCCESS){
        if(png.getWidth()>1024 || !fitImage(png.getWidth(),png.getHeight(),top,height))status="Image too large; convert first";
        else {
          pngRow=new(std::nothrow) uint16_t[png.getWidth()];
          if(!pngRow)status="Not enough memory";
          else {if(png.decode(nullptr,0)==PNG_SUCCESS)status="";delete[] pngRow;pngRow=nullptr;}
        }
        png.close();
      }
    }else{
      status="Invalid JPG";
      if(jpeg.open(path.c_str(),imageOpen,imageClose,imageRead<JPEGFILE>,imageSeek<JPEGFILE>,jpegDraw)){
        if(!fitImage(jpeg.getWidth(),jpeg.getHeight(),top,height))status="Image too large; convert first";
        else status=jpeg.decode(0,0,0)?"":"JPEG decode error";
        jpeg.close();
      }
    }
    imageFile.close();
  }
  closeCard();
  const String ext=path.substring(path.lastIndexOf('.')+1);
  if(!status.length() && (ext.equalsIgnoreCase("jpg") || ext.equalsIgnoreCase("jpeg")))jpgRenderUs=micros()-started;
  return status;
}
void preview(String name){
  status=renderImage(name,35,215);
  previewOK=!status.length();
  if(previewOK){lcd.setTextSize(1);button(12,263,216,32,"Set wallpaper",0x235B);}
  if(previewOK && jpgRenderUs){
    lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x0843);lcd.setCursor(12,255);
    lcd.printf("JPG: %lu ms%s",(unsigned long)((jpgRenderUs+999)/1000),jpgRenderUs>mediaRenderTargetUs?" (target 70 ms)":"");
  }
  if(status.length()){lcd.fillRect(0,35,240,220,0x0843);lcd.setTextColor(TFT_WHITE,0x0843);lcd.setTextSize(1);lcd.setCursor(10,120);lcd.print(status);}
}
void target(){gx=random(22,218);gy=random(83,235);}
void calibrate(){
  lcd.fillScreen(0x0843);lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);
  lcd.setCursor(45,150);lcd.print("Tap the crosshair center");
  int x=stage?219:20,y=stage?299:20;
  lcd.drawFastHLine(x-10,y,21,TFT_WHITE);lcd.drawFastVLine(x,y-10,21,TFT_WHITE);
}
constexpr uint16_t bg=0x0843;

// --- ui_extra ---
String ssid, password;
bool upper=false, symbols=false, reveal=false;
const char* keys[][4]={{"1234567890","qwertyuiop","asdfghjkl","zxcvbnm"},{"!@#$%^&*()","-_=+[]{};:","'\",.<>/?`","~\\|"}};
// Use the same centered key geometry for drawing and touch.
static int keyLeft(bool sym,int row){return (240-24*strlen(keys[sym][row]))/2;}
static int keyColumn(bool sym,int row,int x){
 int rel=x-keyLeft(sym,row);
 return rel>=0&&rel<24*int(strlen(keys[sym][row]))?rel/24:-1;
}
static void lightKey(int x,int y,int w,int h,const char* text,bool accent=false,int size=1){
 uint16_t face=accent?0xAEDF:0xFFFF;
 lcd.fillRoundRect(x,y+2,w,h,4,0x94B2);
 lcd.fillRoundRect(x,y,w,h,4,face);
 lcd.setTextSize(size);lcd.setTextColor(0x2104,face);
 lcd.setCursor(x+(w-int(strlen(text))*6*size)/2,y+(h-8*size)/2);lcd.print(text);
}
static void lightRows(bool sym,bool shift,int top,int pitch){
 lcd.fillRect(0,top-3,240,4*pitch+3,0xCE79);
 for(int r=0;r<4;r++)for(int c=0;keys[sym][r][c];c++){
  char k=keys[sym][r][c], text[]={char(shift?toupper(k):k),0};
  lightKey(keyLeft(sym,r)+c*24+1,top+r*pitch,22,pitch-5,text,false,2);
 }
}
void wifiKeyboard(bool lesson=false){
 lcd.fillScreen(bg);lcd.setTextSize(2);center(lesson?"Edit lesson":"Wi-Fi password",120,19,1);
 lcd.setTextSize(1);lcd.setCursor(8,42);lcd.print(lesson?"Enter a subject":ssid.substring(0,36));
 lcd.setCursor(8,64);String val=reveal?password:String();if(!reveal)for(unsigned i=0;i<password.length();i++)val+='*';
 lcd.print(val.substring(val.length()>36?val.length()-36:0));
 lightRows(symbols,upper,88,34);
 lcd.fillRect(0,224,240,77,0xCE79);
 lightKey(2,225,53,30,"Shift",upper);lightKey(59,225,55,30,symbols?"ABC":"123/#",symbols);
 lightKey(118,225,55,30,"Space");lightKey(177,225,61,30,"Delete");
 lightKey(8,263,90,30,lesson?"Cancel":reveal?"Hide":"Show");
 lightKey(115,263,115,30,lesson?"Save":"Connect",true);
}
char chess[64];int selected=-1;const char* chessStatus="Your move";
void chessReset(){memcpy(chess,"rnbqkbnrpppppppp................................PPPPPPPPRNBQKBNR",64);selected=-1;chessStatus="Your move";}
bool shape(int a,int b,bool attack=false){
 if(a==b||chess[a]=='.')return false;
 bool w=isupper(chess[a]);int dx=b%8-a%8,dy=b/8-a/8,X=abs(dx),Y=abs(dy);
 switch(tolower(chess[a])){
 case 'p':{int d=w?-1:1;if(attack||chess[b]!='.')return X==1&&dy==d;return !X&&(dy==d||(dy==2*d&&a/8==(w?6:1)&&chess[a+8*d]=='.'));}
 case 'n':return X*Y==2;
 case 'k':return X<=1&&Y<=1;
 case 'b':if(X!=Y)return false;break;
 case 'r':if(X&&Y)return false;break;
 case 'q':if(X&&Y&&X!=Y)return false;break;
 default:return false;
 }
 int step=(dx>0)-(dx<0)+8*((dy>0)-(dy<0));for(int j=a+step;j!=b;j+=step)if(chess[j]!='.')return false;return true;
}
bool checked(bool w){int k=0;while(k<64&&chess[k]!=(w?'K':'k'))++k;if(k==64)return true;
 for(int i=0;i<64;i++)if(chess[i]!='.'&&bool(isupper(chess[i]))!=w&&shape(i,k,true))return true;return false;}
bool legal(int a,int b,bool w){char p=chess[a],q=chess[b];if(p=='.'||bool(isupper(p))!=w||(q!='.'&&(bool(isupper(q))==w||tolower(q)=='k'))||!shape(a,b))return false;
 chess[b]=p;chess[a]='.';bool ok=!checked(w);chess[a]=p;chess[b]=q;return ok;}
void playChess(int a,int b){char p=chess[a];chess[a]='.';chess[b]=p=='P'&&b<8?'Q':p=='p'&&b>=56?'q':p;}
int pieceValue(char p){switch(tolower(p)){case 'p':return 10;case 'n':case 'b':return 30;case 'r':return 50;case 'q':return 90;default:return 0;}}
bool chessOver=false;
int botLevel=1;
const char* bots[]={"Easy", "Normal", "Hard"};
void chessDraw(){
 lcd.setTextSize(1);lcd.setCursor(8,9);lcd.print(chessStatus);
 for(int i=0;i<64;i++){int x=22+i%8*28,y=26+i/8*28;uint16_t c=i==selected?0xFDE0:(i/8+i%8)%2?0x6478:0xDF3F;
  lcd.fillRect(x-14,y,28,28,c);char p=chess[i];if(p=='.')continue;
  uint16_t ink=isupper(p)?0xFFF5:0x10A5;char t=tolower(p);
  lcd.fillRoundRect(x-10,y+21,21,5,2,0x39E7);
  lcd.fillRoundRect(x-9,y+20,19,4,2,ink);lcd.fillTriangle(x-7,y+19,x+7,y+19,x,y+8,ink);
  if(t=='p'||t=='b'){lcd.fillCircle(x,y+8,t=='p'?4:5,ink);if(t=='b')lcd.drawLine(x,y+8,x+4,y+4,c);}
  if(t=='n'){lcd.fillTriangle(x-9,y+14,x+6,y+15,x+2,y+4,ink);lcd.fillTriangle(x+2,y+3,x+6,y+12,x+3,y+9,ink);lcd.fillCircle(x-2,y+9,1,c);}
  if(t=='r'){lcd.fillRect(x-7,y+8,15,6,ink);for(int j=-7;j<=5;j+=6)lcd.fillRect(x+j,y+5,3,4,ink);}
  if(t=='q'){for(int j=-6;j<=6;j+=6){lcd.fillTriangle(x+j,y+7,x-5,y+14,x+5,y+14,ink);lcd.fillCircle(x+j,y+6,2,ink);}}
  if(t=='k'){lcd.fillRect(x-2,y+3,5,13,ink);lcd.fillRect(x-6,y+6,13,3,ink);}
 }
 button(10,258,90,32,"Reset",0x3186);
 button(108,258,122,32,bots[botLevel],0x235B);
}
void chessTap(int x,int y){
 if(y>=258&&y<290&&x<100){chessReset();chessOver=false;return;}
 if(y>=258&&y<290&&x>=108){botLevel=(botLevel+1)%3;chessReset();chessOver=false;return;}
 if(chessOver||x<8||x>=232||y<26||y>=250)return;
 int i=(y-26)/28*8+(x-8)/28;
 if(isupper(chess[i])){selected=selected==i?-1:i;return;}
 if(selected<0||!legal(selected,i,true))return;
 playChess(selected,i);selected=-1;
 int from=-1,to=-1,best=-10000;
 for(int a=0;a<64;a++)for(int b=0;b<64;b++)if(legal(a,b,false)){
  int s=pieceValue(chess[b])*3+(chess[a]=='p'&&b>=56?240:0)+int(random(8));
  char p=chess[a],q=chess[b];chess[b]=p;chess[a]='.';
  for(int j=0;j<64;j++)if(legal(j,b,true)){s-=pieceValue(p)*2;break;}
  if(botLevel==2){int risk=0;for(int j=0;j<64;j++)if(legal(j,b,true))risk=max(risk,pieceValue(p)*3-pieceValue(chess[j]));s-=risk;s+=14-abs(2*(b%8)-7)-abs(2*(b/8)-7);}
  if(botLevel==0)s=random(10000);
  chess[a]=p;chess[b]=q;if(s>best){best=s;from=a;to=b;}
 }
 if(from<0){chessOver=true;chessStatus=checked(false)?"Checkmate - you win":"Stalemate";return;}
 playChess(from,to);bool check=checked(true);
 for(int a=0;a<64;a++)for(int b=0;b<64;b++)if(legal(a,b,true)){chessStatus=check?"Check - your move":"Your move";return;}
 chessOver=true;chessStatus=check?"Checkmate - computer wins":"Stalemate";
}



// --- browser ---

// --- ddg_root ---
#include <WiFiClientSecure.h>
static const char browserRoots[]=R"PEM(
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFazCCA1OgAwIBAgIRAIIQz7DSQONZRGPgu2OCiwAwDQYJKoZIhvcNAQELBQAw
TzELMAkGA1UEBhMCVVMxKTAnBgNVBAoTIEludGVybmV0IFNlY3VyaXR5IFJlc2Vh
cmNoIEdyb3VwMRUwEwYDVQQDEwxJU1JHIFJvb3QgWDEwHhcNMTUwNjA0MTEwNDM4
WhcNMzUwNjA0MTEwNDM4WjBPMQswCQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJu
ZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBY
MTCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK3oJHP0FDfzm54rVygc
h77ct984kIxuPOZXoHj3dcKi/vVqbvYATyjb3miGbESTtrFj/RQSa78f0uoxmyF+
0TM8ukj13Xnfs7j/EvEhmkvBioZxaUpmZmyPfjxwv60pIgbz5MDmgK7iS4+3mX6U
A5/TR5d8mUgjU+g4rk8Kb4Mu0UlXjIB0ttov0DiNewNwIRt18jA8+o+u3dpjq+sW
T8KOEUt+zwvo/7V3LvSye0rgTBIlDHCNAymg4VMk7BPZ7hm/ELNKjD+Jo2FR3qyH
B5T0Y3HsLuJvW5iB4YlcNHlsdu87kGJ55tukmi8mxdAQ4Q7e2RCOFvu396j3x+UC
B5iPNgiV5+I3lg02dZ77DnKxHZu8A/lJBdiB3QW0KtZB6awBdpUKD9jf1b0SHzUv
KBds0pjBqAlkd25HN7rOrFleaJ1/ctaJxQZBKT5ZPt0m9STJEadao0xAH0ahmbWn
OlFuhjuefXKnEgV4We0+UXgVCwOPjdAvBbI+e0ocS3MFEvzG6uBQE3xDk3SzynTn
jh8BCNAw1FtxNrQHusEwMFxIt4I7mKZ9YIqioymCzLq9gwQbooMDQaHWBfEbwrbw
qHyGO0aoSCqI3Haadr8faqU9GY/rOPNk3sgrDQoo//fb4hVC1CLQJ13hef4Y53CI
rU7m2Ys6xt0nUW7/vGT1M0NPAgMBAAGjQjBAMA4GA1UdDwEB/wQEAwIBBjAPBgNV
HRMBAf8EBTADAQH/MB0GA1UdDgQWBBR5tFnme7bl5AFzgAiIyBpY9umbbjANBgkq
hkiG9w0BAQsFAAOCAgEAVR9YqbyyqFDQDLHYGmkgJykIrGF1XIpu+ILlaS/V9lZL
ubhzEFnTIZd+50xx+7LSYK05qAvqFyFWhfFQDlnrzuBZ6brJFe+GnY+EgPbk6ZGQ
3BebYhtF8GaV0nxvwuo77x/Py9auJ/GpsMiu/X1+mvoiBOv/2X/qkSsisRcOj/KK
NFtY2PwByVS5uCbMiogziUwthDyC3+6WVwW6LLv3xLfHTjuCvjHIInNzktHCgKQ5
ORAzI4JMPJ+GslWYHb4phowim57iaztXOoJwTdwJx4nLCgdNbOhdjsnvzqvHu7Ur
TkXWStAmzOVyyghqpZXjFaH3pO3JLF+l+/+sKAIuvtd7u+Nxe5AW0wdeRlN8NwdC
jNPElpzVmbUq4JUagEiuTDkHzsxHpFKVK7q4+63SM1N95R1NbdWhscdCb+ZAJzVc
oyi3B43njTOQ5yOf+1CceWxG1bQVs5ZufpsMljq4Ui0/1lvh+wjChP4kqKOJ2qxq
4RgqsahDYVvTH9w7jXbyLeiNdd8XM2w9U/t7y0Ff/9yi0GE44Za4rF2LN9d11TPA
mRGunUHBcnWEvgJBQl9nJEiU0Zsnvgc/ubhPgXRR4Xq37Z0j4r7g1SgEEzwxA57d
emyPxgcYxn/eR44/KJ4EBs+lVDR3veyJm+kXQ99b21/+jh5Xos1AnX5iItreGCc=
-----END CERTIFICATE-----
)PEM";


String webAddress, webText;
bool wikiSearch=false;
constexpr unsigned MaxSearchResults=24;
bool searchMode=true, results=false, linkedPage=false;
String resultLinks[MaxSearchResults], resultTitles[MaxSearchResults], pageTitle;
unsigned resultCount=0, resultStart=0;
void browsePage(String url);
String resultURL(String href){
 href.replace("&amp;","&");
 int param=href.indexOf("uddg=");
 if(param>=0&&(href.startsWith("/l/?")||href.startsWith("//duckduckgo.com/l/?")||href.startsWith("https://duckduckgo.com/l/?"))){
  int end=href.indexOf('&',param+5); String enc=href.substring(param+5,end<0?href.length():end); href="";
  auto digit=[](char c){return c>='0'&&c<='9'?c-'0':tolower(c)>='a'&&tolower(c)<='f'?tolower(c)-'a'+10:-1;};
  for(unsigned i=0;i<enc.length();i++){
   int a,b; if(enc[i]=='%'&&i+2<enc.length()&&(a=digit(enc[i+1]))>=0&&(b=digit(enc[i+2]))>=0){href+=char(a*16+b);i+=2;}else href+=enc[i];
  }
 }
 if(href.length()>1024||(!href.startsWith("http://")&&!href.startsWith("https://")))return "";
 for(unsigned i=0;i<href.length();i++)if((unsigned char)href[i]<=32||href[i]==127)return "";
 return href;
}
unsigned webOffset=0;
bool webEditing=true, webSymbols=false;
const char* webKeys[2][4]={{"1234567890","qwertyuiop","asdfghjkl.","zxcvbnm/-_"},{"~!@#$%^&*?","-_=+[]{};:","'\",.<>/?`","|/01234567"}};
void browserDraw(){
 lcd.setTextSize(1);lcd.setCursor(8,12);lcd.print(searchMode?(wikiSearch?"Wikipedia - Search":"DuckDuckGo - Search"):"Browser - HTML / WML");
 lcd.setCursor(8,38);lcd.print(webAddress.substring(webAddress.length()>37?webAddress.length()-37:0));
 if(webEditing){
  for(int r=0;r<4;r++)for(int c=0;webKeys[webSymbols][r][c];c++){
   char label[]={webKeys[webSymbols][r][c],0};button(c*24,75+r*34,23,31,label,0x3186);
  }
  button(4,263,110,31,searchMode?(wikiSearch?"DuckDuckGo":"HTML / WML"):"Search mode",0x235B);
  button(120,263,116,31,"Space",0x235B);
  button(4,221,58,34,"Sym",0x235B);button(66,221,84,34,"Delete",0x235B);button(154,221,82,34,searchMode?"Search":"Open",0x04B2);
 }else if(results){
  for(unsigned i=resultStart;i<resultCount&&i<resultStart+6;i++)
   button(12,60+(i-resultStart)*34,216,29,resultTitles[i].substring(0,34).c_str(),resultLinks[i].length()?0x235B:0x3186);
  button(4,270,70,30,"Edit",0x235B);
  if(resultStart)button(82,270,70,30,"Prev",0x235B);
  if(resultStart+6<resultCount)button(160,270,76,30,"Next",0x235B);
 }else{
  if(pageTitle.length()){lcd.fillRect(4,47,232,10,0x235B);lcd.setCursor(8,48);lcd.setTextColor(TFT_WHITE,0x235B);lcd.print(pageTitle.substring(0,37));}
  for(unsigned i=webOffset;i<webText.length()&&i<webOffset+740;i++){unsigned j=i-webOffset;if(j%37==0)lcd.setCursor(8,58+(j/37)*9);lcd.setTextColor(!searchMode && (i/37)%2==0?0xBFFF:TFT_WHITE);lcd.write(webText[i]);}
  button(4,270,70,30,linkedPage?"Results":"Edit",0x235B);
  if(webOffset)button(82,270,70,30,"Prev",0x235B);
  if(webOffset+740<webText.length())button(160,270,76,30,"Next",0x235B);
 }
}
// Stream only result titles; never buffer the full page in RAM.
int fetchSearch(const String& url,bool wiki){
 WiFiClientSecure tls;tls.setCACert(browserRoots);tls.setHandshakeTimeout(6);
 HTTPClient req;req.setConnectTimeout(4000);req.setTimeout(5000);req.useHTTP10(true);
 req.setUserAgent(wiki?"freertnb32/1.0 (CYD Wikipedia reader)":"Mozilla/5.0");
 if(!req.begin(tls,url))return -1;
 req.addHeader("Accept-Encoding","identity");
 int status=req.GET();webText="";
 if(status==200){
  auto* stream=req.getStreamPtr();int left=req.getSize();
  String tag,title,href;tag.reserve(1536);title.reserve(144);
  bool inTag=false,capture=false,wikiHeading=false;unsigned n=0;uint32_t start=millis();
  for(unsigned bytes=0;bytes<196608&&left!=0&&n<MaxSearchResults&&millis()-start<8000;){
   if(!stream->available()){if(!req.connected())break;delay(2);continue;}
   int c=stream->read();if(c<0)continue;++bytes;if(left>0)--left;
   if(!inTag&&c=='<'){inTag=true;tag="";}
   else if(inTag&&c=='>'){
    inTag=false;tag.trim();
    if(wiki && tag.startsWith("div ") && tag.indexOf("mw-search-result-heading")>=0)wikiHeading=true;
    if(tag.startsWith("a ")&&(wiki?wikiHeading:(tag.indexOf("result__a")>=0||tag.indexOf("result-link")>=0))){wikiHeading=false;capture=true;title="";href="";
     int h=tag.indexOf(" href="); if(h>=0){h+=6;char q=tag[h++];if(q=='"'||q==39){int e=tag.indexOf(q,h);if(e>h){String target=tag.substring(h,e);if(wiki&&target.startsWith("/wiki/"))target="https://en.wikipedia.org"+target;href=resultURL(target);}}}}
    else if(capture&&tag=="/a"){
     capture=false;title.trim();if(!title.length()||!href.length())continue;
     title.replace("&quot;","\"");title.replace("&#x27;","'");title.replace("&amp;","&");
     resultLinks[n]=href;resultTitles[n++]=title;resultCount=n;
    }
   }else if(inTag){if(tag.length()<1536)tag+=char(c);}
   else if(capture&&title.length()<144){if(c>32&&c<127)title+=char(c);else if(c<=32&&title.length()&&!title.endsWith(" "))title+=' ';}
  }
 }
 req.end();return status;
}
void browserTap(int x,int y){
 if(!webEditing&&results){
  if(y>=60&&y<264){unsigned i=resultStart+(y-60)/34;if(i<resultCount&&(y-60)%34<29&&resultLinks[i].length()){results=false;linkedPage=true;webOffset=0;browsePage(resultLinks[i]);}}
  else if(y>=270&&y<300){if(x<78){webEditing=true;results=false;}else if(x<156&&resultStart)resultStart-=6;else if(x>=156&&resultStart+6<resultCount)resultStart+=6;}
  return;
 }
 if(!webEditing){if(y>=270&&y<300){if(x<78){if(linkedPage){results=true;linkedPage=false;}else webEditing=true;}else if(x<156&&webOffset)webOffset-=740;else if(x>=156&&webOffset+740<webText.length())webOffset+=740;}return;}
 if(y>=263&&y<294){if(x<116){if(wikiSearch)wikiSearch=false;else searchMode=!searchMode;webAddress="";}else if(webAddress.length()<(searchMode?32:160))webAddress+=' ';return;}
 if(y>=75&&y<211){int r=(y-75)/34,c=x/24;if(c<int(strlen(webKeys[webSymbols][r]))&&webAddress.length()<(searchMode?32:160))webAddress+=webKeys[webSymbols][r][c];return;}
 if(y<221||y>=255)return;
 if(x<64){webSymbols=!webSymbols;return;}
 if(x<152){if(webAddress.length())webAddress.remove(webAddress.length()-1);return;}
 if(searchMode&&!webAddress.length())return;
 webEditing=false;webOffset=0;pageTitle="";linkedPage=results=false;resultStart=resultCount=0;
 if(WiFi.status()!=WL_CONNECTED){webText="Offline. Connect via Wi-Fi first.";return;}
 lcd.fillRect(0,54,240,210,0x0843);
 lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x0843);
 lcd.setCursor(8,62);lcd.print("Loading...");
 if(searchMode){
  if(time(nullptr)<1700000000){webText="Clock not synced yet. Wait a moment after connecting to Wi-Fi, then tap Edit and Open.";return;}
  String query;
  const char* hex="0123456789ABCDEF";
  for(unsigned char c:webAddress){if(isalnum(c))query+=char(c);else{query+='%';query+=hex[c>>4];query+=hex[c&15];}}
  if(wikiSearch){
   int status=fetchSearch(String("https://en.wikipedia.org/w/index.php?title=Special:Search&fulltext=1&search=")+query,true);
   if(resultCount)results=true;
   else webText=status==200?String("No readable Wikipedia results. Try another query."):String("Wikipedia request failed (code ")+status+").";
   return;
  }
  for(int attempt=0;attempt<2;attempt++){
   String url=String("https://html.duckduckgo.com")+(attempt?"/lite/?q=":"/html/?q=")+query;
   int status=fetchSearch(url,false);
   if(resultCount){results=true;return;}
   if(status<0){webText=String("HTTPS connection failed (error ")+status+"). Check Wi-Fi, internet access and clock.";return;}
   if(attempt)webText=status==200?"No readable results. Try another query.":String("DuckDuckGo HTTP ")+status+". The site may require a browser check. Try again later.";
  }
  return;
 }
 browsePage(webAddress);
}
void browsePage(String url){
 pageTitle="";
 if(WiFi.status()!=WL_CONNECTED){webText="Offline. Connect via Wi-Fi first.";return;}
 url.trim();
 if(!url.length()){webText="Enter a web address.";return;}
 if(url.indexOf("://")<0)url="https://"+url;
 if(!resultURL(url).length()){webText="Invalid HTTP or HTTPS address.";return;}
 bool secure=url.startsWith("https://");
 WiFiClient client;
 WiFiClientSecure tls;
 if(secure){
  if(time(nullptr)<1700000000){webText="Clock not synced. Wait after connecting to Wi-Fi and retry.";return;}
  tls.setCACert(browserRoots);tls.setHandshakeTimeout(6);
 }
 HTTPClient http;
 http.setConnectTimeout(4000);http.setTimeout(4500);http.useHTTP10(true);
 if(!(secure?http.begin(tls,url):http.begin(client,url))){webText="Invalid address.";return;}
 http.addHeader("Accept","text/html, text/vnd.wap.wml, text/plain");
 http.addHeader("Accept-Encoding","identity");
 const char* headers[]={"Content-Type"}; http.collectHeaders(headers,1);
 int status=http.GET();webText="";
 if(status<0){
  char detail[128]={};int tlsCode=secure?tls.lastError(detail,sizeof(detail)):0;
  webText=String(secure?"HTTPS: ":"HTTP: ")+HTTPClient::errorToString(status);
  if(tlsCode){webText+=String(". TLS ")+tlsCode+": "+detail;}
 }
 else if(status>=300&&status<400)webText="Redirect. Enter the final address manually.";
 else if(status!=200)webText=String("HTTP status: ")+status;
 else{
  String type=http.header("Content-Type");type.toLowerCase();
  if(type.indexOf("wmlc")>=0){webText="Compiled WML is not supported. Use a text WML page.";http.end();return;}
  bool tag=false,space=false,hidden=false,heading=false;String element;
  auto newline=[&](){while(webText.length()%37)webText+=' ';};auto stream=http.getStreamPtr();int left=http.getSize();uint32_t start=millis();unsigned bytes=0;
  while(left!=0&&webText.length()<11840&&bytes<196608&&millis()-start<6500){
   if(!stream->available()){if(!http.connected())break;delay(2);continue;}
   int c=stream->read();if(c<0)continue;++bytes;if(left>0)--left;
   if(c=='<'&&!tag){tag=true;element="";space=true;}
   else if(c=='>'&&tag){
    tag=false;element.toLowerCase();int end=element.indexOf(' ');String name=end<0?element:element.substring(0,end);
    if(name=="title"||name=="h1")heading=!pageTitle.length();
    if(name=="/title"||name=="/h1")heading=false;
    if(name=="script"||name=="style")hidden=true;
    if(name=="/script"||name=="/style")hidden=false;
    if(!hidden&&(name=="br"||name=="br/"||name=="/p"||name=="card"||name=="/div"||name=="/li"||name=="/h1"||name=="/h2"))newline();
    if(!hidden&&(name=="img")){if(webText.length()%37>29)newline();webText+="[image]";}
   }else if(tag){if(element.length()<128)element+=char(c);}
   else if(!hidden){if(c<=32)space=true;else if(c<127){if(heading&&pageTitle.length()<37){if(space&&pageTitle.length())pageTitle+=' ';pageTitle+=char(c);}
    if(space&&webText.length())webText+=' ';space=false;webText+=char(c);}}
  }
  if(!webText.length())webText="No readable text.";
 }
 http.end();
}


uint32_t wifiStarted;
bool wifiJoining=false, wifiPending=false, wifiSave=false;
struct SavedWifi { char name[33]; char key[65]; };
SavedWifi savedWifi{};
Preferences wifiPrefs;
String joinKey;
uint8_t wifiRetries=0;
int wifiOffset=0;
std::atomic<uint8_t> wifiReason{0};
String wifiFailure;
int lockedMinute=-1;
void lockClock(){
 struct tm now; time_t t=time(nullptr); int minute=t>1700000000?t/60:-2;
 if(minute==lockedMinute)return; lockedMinute=minute;
 lcd.fillRect(0,88,240,82,0);lcd.setTextColor(TFT_WHITE);lcd.setTextSize(2);
 if(minute<0){center("--:--",120,104,1);lcd.setTextSize(1);lcd.setCursor(60,138);lcd.print("Connect Wi-Fi for time");return;}
 localtime_r(&t,&now);char text[24];strftime(text,sizeof(text),"%H:%M",&now);center(text,120,104,1);
 strftime(text,sizeof(text),"%Y-%m-%d",&now);lcd.setCursor(60,138);lcd.print(text);
}
struct Ledge {int x,y,w;};
const Ledge ledges[]={{0,212,240},{48,172,64},{122,132,65},{66,92,58},{155,52,71}};
int px=15,py=198,vy=0;
bool grounded=true, won=false;
void hero(){lcd.fillRoundRect(px,py,12,14,3,0xffe0);lcd.fillRect(px+7,py+4,2,2,0);}
void gameStep(int dir,bool jump){
  if(won)return;
  int oldX=px,oldY=py;
  px=constrain(px+dir*3,0,228);
  if(jump && grounded)vy=-12;
  grounded=false;
  vy=min(vy+1,10); py=max(35,py+vy); if(py==35 && vy<0)vy=0;
  if(vy>=0)for(const auto &l:ledges){
    if(oldY+14<=l.y && py+14>=l.y && px+12>l.x && px<l.x+l.w){py=l.y-14;vy=0;grounded=true;break;}
  }
  if(px!=oldX || py!=oldY){lcd.fillRect(oldX,oldY,12,14,bg);hero();}
  if(grounded && py==38 && px>=202){won=true;lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);lcd.setCursor(80,224);lcd.print("Goal reached!");}
}
// First-person raycasting. Update in strips without clearing the view.
const char maze[][9]={"########","#......#","#.##.#.#","#....#.#","###....#","#...##.#","#.....G#","########"};
float mx=1.5f,my=1.5f,angle=0;
bool escaped=false, stickHeld=false;
int stickX=62,stickY=264;
void stick(int x,int y){
  lcd.fillCircle(62,264,43,0x3186);
  lcd.drawCircle(62,264,42,0x7bef);
  lcd.fillCircle(x,y,12,0x07ff);
  stickX=x;stickY=y;
}
char cell(float x,float y){return x>=0&&x<8&&y>=0&&y<8?maze[int(y)][int(x)]:'#';}
void scene(){
  uint16_t frame[200][3]; // Only needed while rendering the maze.
  float cs=cosf(angle),sn=sinf(angle);
  for(int x=0;x<240;x+=3){
    float side=(x-120)*0.0055f,dx=cs-sn*side,dy=sn+cs*side,d=0.04f;
    char hit='.';
    for(;d<12;d+=0.04f){hit=cell(mx+dx*d,my+dy*d);if(hit!='.')break;}
    int h=min(100,int(68/d));
    uint16_t wall=hit=='G'?0x07e0:d<2?0x5dff:d<4?0x3375:0x2190;
    for(int y=0;y<200;y++){
      uint16_t c=abs(y-100)<h?wall:y<100?0x10a6:0x2945;
      frame[y][0]=frame[y][1]=frame[y][2]=c;
    }
    lcd.drawRGBBitmap(x,0,&frame[0][0],3,200);
  }
}
void mazeStep(bool down,bool fresh,int x,int y){
  static uint32_t tick=0;
  if(!down){if(stickHeld)stick(62,264);stickHeld=false;return;}
  if(fresh){

    stickHeld=hypotf(x-62,y-264)<=44;
  }
  if(!stickHeld || escaped || millis()-tick<45)return;
  tick=millis();
  float dx=x-62,dy=y-264,r=hypotf(dx,dy);
  if(r>29){dx*=29/r;dy*=29/r;}
  int sx=62+int(dx),sy=264+int(dy);
  if(sx!=stickX||sy!=stickY)stick(sx,sy);
  if(r<5)return;
  float old=angle, ox=mx,oy=my;
  if(fabsf(dx)>4)angle+=dx*0.0038f;
  if(fabsf(dy)>4){
    float step=-dy*0.003f, nx=mx+cosf(angle)*step, ny=my+sinf(angle)*step;
    if(cell(nx,my)!='#')mx=nx;
    if(cell(mx,ny)!='#')my=ny;
  }
  if(old!=angle||ox!=mx||oy!=my)scene();
  if(cell(mx,my)=='G'){
    escaped=true;lcd.setTextColor(TFT_WHITE,bg);lcd.setCursor(10,211);lcd.print("Exit found!");
  }
}
// Shared single-touch joystick for the 2D games.
int fx=120,fy=145;
int bx=5,by=5; uint8_t blocks[11][12]; bool quarry=false; int ore=0;
const uint16_t blockColor[]={0x0843,0x65a5,0x8b45,0x7bef,0xffe0};
int snake[132],length=3,food=0,heading=1; bool lost=false;
void newFood(){
  if(length==132){food=-1;lost=true;return;}
  do{food=random(132);int i=0;while(i<length && snake[i]!=food)++i;if(i==length)return;}while(true);
}
void resetSnake(){length=3;snake[0]=64;snake[1]=63;snake[2]=62;heading=1;lost=false;newFood();}
void tile(int pos,uint16_t color){if(pos>=0)lcd.fillRect(12+(pos%12)*18,39+(pos/12)*15,17,14,color);}
void face(){lcd.fillCircle(gx,gy,11,0xffe0);lcd.fillCircle(gx-4,gy-3,1,0);lcd.fillCircle(gx+4,gy-3,1,0);lcd.drawFastHLine(gx-4,gy+4,9,0);}
void player(int x,int y){lcd.fillCircle(x,y,6,0x07ff);}
void draw();
int carX=120, carY=180, droneX=80, droneY=45, shotY=-1, shotX=0;
unsigned long carsScore=0;
void carsFrame(){
  lcd.fillRect(26,39,188,164,0x3186);
  for(int y=42;y<195;y+=22)lcd.fillRect(118,y,4,11,0x8410);
  lcd.fillRoundRect(carX-7,carY-10,14,20,3,0x07ff);
  lcd.fillRect(carX-4,carY-5,8,5,0x0843);
  lcd.fillCircle(droneX,droneY,7,0xf81f);
  if(shotY>=42)lcd.fillRect(shotX-1,shotY,3,5,0xffe0);
  lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x3186);lcd.setCursor(30,42);lcd.printf("Score: %lu",carsScore);
}
void carsStep(bool down,bool fresh,int x,int y){
  static uint32_t tick=0;
  if(!down){if(stickHeld)stick(62,264);stickHeld=false;}
  if(down&&fresh){stickHeld=hypotf(x-62,y-264)<=44;
    if(x>=152&&y>=219&&y<267){shotX=carX;shotY=carY-12;}}
  if(millis()-tick<90)return;
  tick=millis();
  if(stickHeld){int a=constrain(x-62,-28,28),b=constrain(y-264,-28,28);
    stick(62+a,264+b);carX=constrain(carX+a/5,35,205);carY=constrain(carY+b/5,80,191);}
  droneY+=3;
  if(shotY>=42){shotY-=6;if(abs(shotX-droneX)<10&&abs(shotY-droneY)<10){++carsScore;droneY=204;shotY=-1;}}
  if(droneY>=195){droneY=51;droneX=random(35,206);}
  carsFrame();
}
void arcade(bool down,bool fresh,int x,int y){
  static uint32_t tick=0;
  
  if(!down){if(stickHeld)stick(62,264);stickHeld=false;}
  if(down&&fresh){

    stickHeld=hypotf(x-62,y-264)<=44;
    if(page==12&&x>=152&&y>=214&&y<256){if(quarry){if(blocks[by][bx]==4)++ore;blocks[by][bx]=0;}else blocks[by][bx]=(blocks[by][bx]+1)%4;draw();return;}
    if(page==13&&x>=152&&y>=214&&y<256){resetSnake();draw();return;}
  }
  int dx=0,dy=0;
  if(down&&stickHeld){float a=x-62,b=y-264,r=hypotf(a,b);if(r>29){a*=29/r;b*=29/r;}
    if(stickX!=62+int(a)||stickY!=264+int(b))stick(62+int(a),264+int(b));
    dx=a>8?1:a<-8?-1:0;dy=b>8?1:b<-8?-1:0;
  }
  if(page==9){if(millis()-tick>=28){tick=millis();gameStep(dx,dy<0);}return;}
  if(millis()-tick<(page==5?35:page==12?145:180))return;
  tick=millis();
  if(page==5&&(dx||dy)){
    lcd.fillCircle(fx,fy,6,bg);fx=constrain(fx+dx*4,8,232);fy=constrain(fy+dy*4,58,210);
    if(hypotf(fx-gx,fy-gy)<16){lcd.fillCircle(gx,gy,11,bg);++hits;target();gy=min(gy,204);lcd.setTextColor(TFT_WHITE,bg);lcd.setCursor(12,41);lcd.printf("Score: %d",hits);}face();player(fx,fy);
  }
  if(page==12&&(dx||dy)){
    tile(by*12+bx,blockColor[blocks[by][bx]]);bx=constrain(bx+dx,0,11);by=constrain(by+dy,0,10);
    lcd.drawRect(12+bx*18,39+by*15,17,14,TFT_WHITE);
  }
  if(page==13&&!lost){
    int dir=abs(x-62)>abs(y-264)&&dx?dx:dy?dy*12:dx;
    if((dx||dy)&&dir!=-heading)heading=dir;
    int h=snake[0],n=h+heading;
    bool grow=n==food;lost=n<0||n>=132||(heading==1&&h%12==11)||(heading==-1&&h%12==0);
    for(int j=0;j<length-!grow;j++)if(snake[j]==n)lost=true;
    if(!lost){if(!grow)tile(snake[length-1],bg);else ++length;for(int j=length-1;j>0;--j)snake[j]=snake[j-1];snake[0]=n;tile(n,0x07e0);if(grow){newFood();tile(food,0xf800);}}
    if(lost){lcd.setTextColor(TFT_WHITE,bg);lcd.setCursor(10,211);lcd.print(food<0?"You win!":"Game over");}
  }
}
// Foreground media shares RAM with Wi-Fi, never with another media app.
static bool resumeMediaWifi=false;
static void mediaRamBegin(){
  resumeMediaWifi=WiFi.getMode()!=WIFI_OFF;
  WiFi.scanDelete();
  if(resumeMediaWifi)WiFi.mode(WIFI_OFF);
}
static void mediaRamEnd(){
  if(!resumeMediaWifi)return;
  resumeMediaWifi=false;
  WiFi.mode(WIFI_STA);
  if(!wifiJoining && savedWifi.name[0]){
    ssid=savedWifi.name;joinKey=savedWifi.key;wifiSave=false;
    wifiRetries=0;wifiStarted=millis();wifiJoining=wifiPending=true;
  }
}
constexpr size_t systemRamTarget=120*1024; // Target, not a cap on ESP32 runtime memory.
constexpr size_t gbRamLimit=200*1024;
static_assert(65536+2*160*144<=gbRamLimit,"Game Boy buffers exceed budget");
// --- avi ---
// Small, silent MJPEG AVI player. Only the first video stream is supported.
File aviFile;
bool aviActive=false;
uint32_t aviEnd, aviNext, aviSkipped;
uint32_t aviPeriod,aviTotal,aviShown,aviOverlayUntil;
bool aviPaused,aviOverlay;
const char* aviError;
static void navBar();
void aviControls(){
 lcd.fillRect(0,0,240,27,0x2104);
 lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x2104);lcd.setCursor(5,9);
 const unsigned t=uint64_t(aviShown)*aviPeriod/1000000;
 const unsigned total=uint64_t(aviTotal)*aviPeriod/1000000;
 lcd.printf("%02u:%02u / ",t/60,t%60);
 if(aviTotal)lcd.printf("%02u:%02u",total/60,total%60);else lcd.print("--:--");
 lcd.fillRoundRect(172,3,65,21,4,0x235B);lcd.setTextColor(TFT_WHITE,0x235B);lcd.setCursor(184,9);
 lcd.print(aviPaused?"Resume":"Pause");navBar();
}
uint32_t aviFrameStart,aviFrameSize;
void* aviJpegOpen(const char*,int32_t* size){*size=aviFrameSize;return &aviFile;}
void aviJpegClose(void*){}
int32_t aviJpegRead(JPEGFILE*,uint8_t* buf,int32_t len){
 uint32_t pos=aviFile.position();
 if(len<=0 || pos<aviFrameStart || pos>=aviFrameStart+aviFrameSize)return 0;
 return aviFile.read(buf,min(uint32_t(len),aviFrameStart+aviFrameSize-pos));
}
int32_t aviJpegSeek(JPEGFILE*,int32_t pos){
 return pos>=0 && uint32_t(pos)<=aviFrameSize && aviFile.seek(aviFrameStart+pos)?pos:-1;
}
void aviBus(){SPI.end();SPI.begin(18,19,23,5);}
void aviStop(){
 if(!aviActive)return;
 aviBus();aviFile.close();closeCard();aviActive=false;mediaRamEnd();
}
void aviMessage(const char* s){lcd.setTextSize(1);lcd.setCursor(8,270);lcd.print(s);}
uint32_t aviLE(const uint8_t* p){return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24);}
void aviStart(const String& path){
 aviPaused=aviOverlay=false;aviError=nullptr;aviShown=aviTotal=aviSlowFrames=aviSkipped=0;aviPeriod=33333;
 mediaRamBegin();
 if(!mountCard(16000000)){closeCard();mediaRamEnd();aviError="Cannot read SD";aviMessage(aviError);navBar();return;}
 aviActive=true;aviFile=SD.open(path.c_str());uint8_t h[12];bool found=false;
 if(aviFile&&aviFile.size()<=INT32_MAX&&aviFile.read(h,12)==12&&!memcmp(h,"RIFF",4)&&!memcmp(h+8,"AVI ",4)){
  uint32_t end=min(uint32_t(aviFile.size()),uint32_t(8+uint64_t(aviLE(h+4))>INT32_MAX?INT32_MAX:8+uint64_t(aviLE(h+4))));
  while(aviFile.position()+8<=end&&aviFile.read(h,8)==8){
   uint32_t n=aviLE(h+4),p=aviFile.position();if(n>end-p)break;
   if(!memcmp(h,"LIST",4)&&n>=4&&aviFile.read(h+8,4)==4&&!memcmp(h+8,"movi",4)){aviEnd=p+n;found=true;break;}
   if(!memcmp(h,"LIST",4)&&n>=12&&!memcmp(h+8,"hdrl",4)){
    uint8_t mainHeader[24];
    if(aviFile.read(mainHeader,24)==24 && !memcmp(mainHeader,"avih",4) && aviLE(mainHeader+4)>=16 && n>=28){
     uint32_t period=aviLE(mainHeader+8);
     if(period>=1000 && period<=10000000)aviPeriod=period;
     uint8_t countBytes[4];if(n>=32&&aviFile.read(countBytes,4)==4)aviTotal=aviLE(countBytes);
    }
   }
   if(!aviFile.seek(p+n+(n&1)))break;
  }
 }
 SPI.end();touchBus();
 if(!found){aviStop();aviError="Invalid AVI";aviMessage(aviError);navBar();return;}
 lcd.fillScreen(0);aviNext=micros();aviOverlay=true;aviOverlayUntil=millis()+3000;aviControls();
}
int aviDraw(JPEGDRAW* d){
 const bool doubled=outW==2*sourceW && outH==2*sourceH;
 if(!doubled && (outW!=sourceW || outH!=sourceH))return jpegDraw(d);
 const int scale=doubled?2:1;
 const int x=ix+scale*d->x, y=iy+scale*d->y;
 const int w=scale*d->iWidth, h=scale*d->iHeight;
 // Leave the controls intact rather than painting them over every frame.
 const int top=aviOverlay?max(y,27):y;
 const int bottom=aviOverlay?min(y+h,307):y+h;
 if(top>=bottom)return 1;
 lcd.setAddrWindow(x,top,w,bottom-top);
 if(!doubled){
  lcd.writePixels(d->pPixels+(top-y)*w,uint32_t(w)*(bottom-top));
 }else{
  uint16_t rows[240*4];
  for(int r=top;r<bottom;){
   const int count=min(4,bottom-r);
   for(int i=0;i<count;i++){
    const uint16_t* src=d->pPixels+((r+i-y)/2)*d->iWidth;
    uint16_t* dst=rows+i*w;
    if(i && ((r+i-y)&1))memcpy(dst,dst-w,w*sizeof(uint16_t));
    else for(int c=0;c<d->iWidth;c++)dst[2*c]=dst[2*c+1]=src[c];
   }
   lcd.writePixels(rows,w*count);
   r+=count;
  }
 }
 return 1;
}
void aviStep(){
 if(!aviActive||aviPaused||int32_t(micros()-aviNext)<0)return;
 const uint32_t started=micros();
 aviBus();uint8_t h[12];const char* error=nullptr;unsigned frame=0;
 unsigned skipped=0;
 for(int i=0;i<24;i++){
  if(aviFile.position()+8>aviEnd){error="End of AVI";break;}
  if(aviFile.read(h,8)!=8){error="SD read error";break;}
  uint32_t n=aviLE(h+4),p=aviFile.position();
  if(uint64_t(n)+(n&1)>aviEnd-p){error="Invalid AVI chunk";break;}
  if(!memcmp(h,"LIST",4)&&n>=4&&aviFile.read(h+8,4)==4&&!memcmp(h+8,"rec ",4))continue;
  if(!memcmp(h,"00dc",4)||!memcmp(h,"00db",4)){
   if(n<2){error="Invalid MJPEG frame";break;}
   if(skipped<8 && int32_t(micros()-aviNext)>=int32_t(aviPeriod)){
    if(!aviFile.seek(p+n+(n&1))){error="SD seek error";break;}
    aviNext+=aviPeriod;++skipped;++aviSkipped;++aviShown;
    continue;
   }
   aviFrameStart=p;aviFrameSize=frame=n;
   break;
  }
  if(!aviFile.seek(p+n+(n&1))){error="SD seek error";break;}
 }
 if(frame&&!error){
  const uint32_t now=micros();
  if(uint32_t(now-aviNext)>=aviPeriod)aviNext=now;
  aviNext+=aviPeriod;
  if(!jpeg.open("frame",aviJpegOpen,aviJpegClose,aviJpegRead,aviJpegSeek,aviDraw))error="AVI must contain MJPEG";
  else {
   if(!fitImage(jpeg.getWidth(),jpeg.getHeight(),0,320))error="Invalid frame dimensions";
   else if((sourceW==120 && sourceH==160) || (outW==sourceW && outH==sourceH)){
    if(sourceW==120 && sourceH==160){outW=240;outH=320;ix=iy=0;}
    lcd.startWrite();
    const bool ok=jpeg.decode(0,0,0);
    lcd.endWrite();
    if(!ok)error="JPEG decode error";
   }else if(!jpeg.decode(0,0,0))error="JPEG decode error";
   jpeg.close();
  }
  if(!aviFile.seek(aviFrameStart+frame+(frame&1)))error="SD seek error";
 }
 SPI.end();touchBus();
 if(frame && !error){
  ++aviShown;if(micros()-started>aviRenderTargetUs)++aviSlowFrames;
  if(aviOverlay){
   if(int32_t(millis()-aviOverlayUntil)>=0){
    aviOverlay=false;
    if(iy>0)lcd.fillRect(0,0,240,min(iy,27),0);
    if(iy+outH<320){int bottom=max(307,iy+outH);lcd.fillRect(0,bottom,240,320-bottom,0);}
   }else if(uint64_t(aviShown)*aviPeriod/1000000 != uint64_t(aviShown-1-skipped)*aviPeriod/1000000)aviControls();
  }
 }
 if(error){
  aviStop();aviError=error;aviMessage(error);aviControls();
  if(aviSkipped){lcd.setCursor(8,294);lcd.printf("Skipped frames: %lu",(unsigned long)aviSkipped);}
  if(aviSlowFrames){lcd.setCursor(8,283);lcd.printf("Frames over 33.1 ms: %lu",(unsigned long)aviSlowFrames);}
 }
}



// --- gb_app ---
// Game Boy emulator source, merged from src/gb/gameboy.h.
// License: src/gb/LICENSE.

#ifndef ROM_H
#define ROM_H
int rom_load(const char *);
int rom_init(const unsigned char *);

unsigned int rom_get_mapper(void);

enum {
  NROM,
  MBC1,
  MBC2,
  MMM01,
  MBC3,
  MBC4,
  MBC5,
};
#endif

#ifndef CPU_H
#define CPU_H
void cpu_init(void);
unsigned int cpu_cycle(void);
unsigned short cpu_get_pc();
unsigned int cpu_get_cycles(void);
void cpu_interrupt(unsigned short);
#endif

#ifndef INTERRUPT_H
#define INTERRUPT_H

void interrupt(unsigned int);
void interrupt_disable(void);
void interrupt_enable(void);
unsigned char interrupt_get_IF(void);
void interrupt_set_IF(unsigned char);
unsigned char interrupt_get_mask(void);
void interrupt_set_mask(unsigned char);
int interrupt_pending(void);
int interrupt_flush(void);

enum {
  INTR_VBLANK = 0x01,
  INTR_LCDSTAT = 0x02,
  INTR_TIMER = 0x04,
  INTR_SERIAL = 0x08,
  INTR_JOYPAD = 0x10
};
#endif

#ifndef LCD_H
#define LCD_H
// returns true if frame updated
// otherwise return false
bool lcd_cycle(unsigned int cycles);
int lcd_get_line(void);
unsigned char lcd_get_stat();
void lcd_write_control(unsigned char);
void lcd_write_stat(unsigned char);
void lcd_write_scroll_x(unsigned char);
void lcd_write_scroll_y(unsigned char);
void lcd_write_bg_palette(unsigned char);
void lcd_write_spr_palette1(unsigned char);
void lcd_write_spr_palette2(unsigned char);
void lcd_set_window_y(unsigned char);
void lcd_set_window_x(unsigned char);
void lcd_set_ly_compare(unsigned char);
#endif

#ifndef MBC_H
#define MBC_H
unsigned int MBC1_write_byte(unsigned short, unsigned char);
unsigned int MBC3_write_byte(unsigned short, unsigned char);
#endif

#ifndef MEM_H
#define MEM_H

#include <cinttypes>

void gameboy_mem_init(void);
unsigned char mem_get_byte(unsigned short);
unsigned short mem_get_word(unsigned short);
void mem_write_byte(unsigned short, unsigned char);
void mem_write_word(unsigned short, unsigned short);
void mem_bank_switch(unsigned int);

uint32_t mem_get_bank_switches();
#endif

#ifndef TIMER_H
#define TIMER_H
void timer_set_tac(unsigned char);
void timer_cycle(unsigned int cycles);
unsigned char timer_get_div(void);
unsigned char timer_get_counter(void);
unsigned char timer_get_modulo(void);
unsigned char timer_get_tac(void);
void timer_set_div(unsigned char);
void timer_set_counter(unsigned char);
void timer_set_modulo(unsigned char);
#endif
#include <stdint.h>
#ifndef SDL_H
#define SDL_H
int sdl_update(void);
void sdl_init(void);
void sdl_frame(void);
void sdl_quit(void);
uint8_t *sdl_get_framebuffer(void);
unsigned int sdl_get_buttons(void);
unsigned int sdl_get_directions(void);
#endif

// Emulator implementation (included only by main.cpp).

// cpu
#include <stdio.h>


#define set_HL(x)             \
  do {                        \
    unsigned int macro = (x); \
    c.L = macro & 0xFF;       \
    c.H = macro >> 8;         \
  } while (0)
#define set_BC(x)             \
  do {                        \
    unsigned int macro = (x); \
    c.C = macro & 0xFF;       \
    c.B = macro >> 8;         \
  } while (0)
#define set_DE(x)             \
  do {                        \
    unsigned int macro = (x); \
    c.E = macro & 0xFF;       \
    c.D = macro >> 8;         \
  } while (0)
#define set_AF(x)             \
  do {                        \
    unsigned int macro = (x); \
    c.F = macro & 0xFF;       \
    c.A = macro >> 8;         \
  } while (0)

#define get_AF() ((c.A << 8) | c.F)
#define get_BC() ((c.B << 8) | c.C)
#define get_DE() ((c.D << 8) | c.E)
#define get_HL() ((c.H << 8) | c.L)

/* Flags */
#define set_Z(x) c.F = ((c.F & 0x7F) | ((x) << 7))
#define set_N(x) c.F = ((c.F & 0xBF) | ((x) << 6))
#define set_H(x) c.F = ((c.F & 0xDF) | ((x) << 5))
#define set_C(x) c.F = ((c.F & 0xEF) | ((x) << 4))

#define flag_Z !!((c.F & 0x80))
#define flag_N !!((c.F & 0x40))
#define flag_H !!((c.F & 0x20))
#define flag_C !!((c.F & 0x10))

struct CPU {
  unsigned char H;
  unsigned char L;

  unsigned char D;
  unsigned char E;

  unsigned char B;
  unsigned char C;

  unsigned char A;
  unsigned char F;

  unsigned short SP;
  unsigned short PC;
  unsigned int cycles;
};

static struct CPU c;
static int is_debugged;
static int halted;

void cpu_init(void) {
  c = {}; halted = 0;
  set_AF(0x01B0);
  set_BC(0x0013);
  set_DE(0x00D8);
  set_HL(0x014D);
  c.SP = 0xFFFE;
  c.PC = 0x0100;
  c.cycles = 0;
}

static void RLC(unsigned char reg) {
  unsigned char t, old;

  switch (reg) {
    case 0: /* B */
      old = !!(c.B & 0x80);
      c.B = (c.B << 1) | old;
      set_C(old);
      set_Z(!c.B);
      break;
    case 1: /* C */
      old = !!(c.C & 0x80);
      set_C(old);
      c.C = c.C << 1 | old;
      set_Z(!c.C);
      break;
    case 2: /* D */
      old = !!(c.D & 0x80);
      set_C(old);
      c.D = c.D << 1 | old;
      set_Z(!c.D);
      break;
    case 3: /* E */
      old = !!(c.E & 0x80);
      set_C(old);
      c.E = c.E << 1 | old;
      set_Z(!c.E);
      break;
    case 4: /* H */
      old = !!(c.H & 0x80);
      set_C(old);
      c.H = c.H << 1 | old;
      set_Z(!c.H);
      break;
    case 5: /* L */
      old = !!(c.L & 0x80);
      set_C(old);
      c.L = c.L << 1 | old;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      old = !!(t & 0x80);
      set_C(old);
      t = t << 1 | old;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      break;
    case 7: /* A */
      old = !!(c.A & 0x80);
      c.A = (c.A << 1) | old;
      set_C(old);
      set_Z(!c.A);
      break;
  }

  set_N(0);
  set_H(0);
}

static void RRC(unsigned char reg) {
  unsigned char t, old;

  switch (reg) {
    case 0: /* B */
      old = c.B & 1;
      set_C(old);
      c.B = c.B >> 1 | old << 7;
      set_Z(!c.B);
      break;
    case 1: /* C */
      old = c.C & 1;
      set_C(old);
      c.C = c.C >> 1 | old << 7;
      set_Z(!c.C);
      break;
    case 2: /* D */
      old = c.D & 1;
      set_C(old);
      c.D = c.D >> 1 | old << 7;
      set_Z(!c.D);
      break;
    case 3: /* E */
      old = c.E & 1;
      set_C(old);
      c.E = c.E >> 1 | old << 7;
      set_Z(!c.E);
      break;
    case 4: /* H */
      old = c.H & 1;
      set_C(old);
      c.H = c.H >> 1 | old << 7;
      set_Z(!c.H);
      break;
    case 5: /* L */
      old = c.L & 1;
      set_C(old);
      c.L = c.L >> 1 | old << 7;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      old = t;
      set_C(old);
      t = t >> 1 | old << 7;
      c.cycles += 2;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      break;
    case 7: /* A */
      old = c.A & 1;
      set_C(old);
      c.A = c.A >> 1 | old << 7;
      set_Z(!c.A);
      break;
  }
  set_N(0);
  set_H(0);
}

static void RL(unsigned char reg) {
  unsigned char t, t2;

  switch (reg) {
    case 0: /* B */
      t2 = flag_C;
      set_C(!!(c.B & 0x80));
      c.B = (c.B << 1) | !!(t2);
      set_Z(!c.B);
      break;
    case 1: /* C */
      t2 = flag_C;
      set_C(!!(c.C & 0x80));
      c.C = (c.C << 1) | !!(t2);
      set_Z(!c.C);
      break;
    case 2: /* D */
      t2 = flag_C;
      set_C(!!(c.D & 0x80));
      c.D = (c.D << 1) | !!(t2);
      set_Z(!c.D);
      break;
    case 3: /* E */
      t2 = flag_C;
      set_C(!!(c.E & 0x80));
      c.E = (c.E << 1) | !!(t2);
      set_Z(!c.E);
      break;
    case 4: /* H */
      t2 = flag_C;
      set_C(!!(c.H & 0x80));
      c.H = (c.H << 1) | !!(t2);
      set_Z(!c.H);
      break;
    case 5: /* L */
      t2 = flag_C;
      set_C(!!(c.L & 0x80));
      c.L = (c.L << 1) | !!(t2);
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      t2 = flag_C;
      set_C(!!(t & 0x80));
      t = (t << 1) | !!(t2);
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      c.cycles += 2;
      break;
    case 7: /* A */
      t2 = flag_C;
      set_C(!!(c.A & 0x80));
      c.A = (c.A << 1) | t2;
      set_Z(!c.A);
      break;
  }

  set_N(0);
  set_H(0);
}

static void RR(unsigned char reg) {
  unsigned char t, t2;

  switch (reg) {
    case 0: /* B */
      t2 = flag_C;
      set_C(c.B & 1);
      c.B = (c.B >> 1) | t2 << 7;
      set_Z(!c.B);
      break;
    case 1: /* C */
      t2 = flag_C;
      set_C(c.C & 1);
      c.C = (c.C >> 1) | t2 << 7;
      set_Z(!c.C);
      break;
    case 2: /* D */
      t2 = flag_C;
      set_C(c.D & 1);
      c.D = (c.D >> 1) | t2 << 7;
      set_Z(!c.D);
      break;
    case 3: /* E */
      t2 = flag_C;
      set_C(c.E & 1);
      c.E = (c.E >> 1) | t2 << 7;
      set_Z(!c.E);
      break;
    case 4: /* H */
      t2 = flag_C;
      set_C(c.H & 1);
      c.H = (c.H >> 1) | t2 << 7;
      set_Z(!c.H);
      break;
    case 5: /* L */
      t2 = flag_C;
      set_C(c.L & 1);
      c.L = (c.L >> 1) | t2 << 7;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      t2 = flag_C;
      set_C(t & 1);
      t = (t >> 1) | t2 << 7;
      set_Z(!t);
      mem_write_byte(get_HL(), t);
      c.cycles += 2;
      break;
    case 7: /* A */
      t2 = flag_C;
      set_C(c.A & 1);
      c.A = (c.A >> 1) | (t2 << 7);
      set_Z(!c.A);
      break;
  }
  set_N(0);
  set_H(0);
}

static void SLA(unsigned char reg) {
  unsigned char t;

  switch (reg) {
    case 0: /* B */
      set_C(!!(c.B & 0x80));
      c.B = c.B << 1;
      set_Z(!c.B);
      break;
    case 1: /* C */
      set_C(!!(c.C & 0x80));
      c.C = c.C << 1;
      set_Z(!c.C);
      break;
    case 2: /* D */
      set_C(!!(c.D & 0x80));
      c.D = c.D << 1;
      set_Z(!c.D);
      break;
    case 3: /* E */
      set_C(!!(c.E & 0x80));
      c.E = c.E << 1;
      set_Z(!c.E);
      break;
    case 4: /* H */
      set_C(!!(c.H & 0x80));
      c.H = c.H << 1;
      set_Z(!c.H);
      break;
    case 5: /* L */
      set_C(!!(c.L & 0x80));
      c.L = c.L << 1;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      set_C(!!(t & 0x80));
      t = t << 1;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      c.cycles += 2;
      break;
    case 7: /* A */
      set_C(!!(c.A & 0x80));
      c.A = c.A << 1;
      set_Z(!c.A);
      break;
  }

  set_H(0);
  set_N(0);
}

static void SRA(unsigned char reg) {
  unsigned char old, t;

  switch (reg) {
    case 0: /* B */
      set_C(c.B & 1);
      old = c.B & 0x80;
      c.B = c.B >> 1 | old;
      set_Z(!c.B);
      break;
    case 1: /* C */
      set_C(c.C & 1);
      old = c.C & 0x80;
      c.C = c.C >> 1 | old;
      set_Z(!c.C);
      break;
    case 2: /* D */
      set_C(c.D & 1);
      old = c.D & 0x80;
      c.D = c.D >> 1 | old;
      set_Z(!c.D);
      break;
    case 3: /* E */
      set_C(c.E & 1);
      old = c.E & 0x80;
      c.E = c.E >> 1 | old;
      set_Z(!c.E);
      break;
    case 4: /* H */
      set_C(c.H & 1);
      old = c.H & 0x80;
      c.H = c.H >> 1 | old;
      set_Z(!c.H);
      break;
    case 5: /* L */
      set_C(c.L & 1);
      old = c.L & 0x80;
      c.L = c.L >> 1 | old;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      set_C(t & 1);
      old = t & 0x80;
      t = t >> 1 | old;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      break;
    case 7: /* A */
      set_C(c.A & 1);
      old = c.A & 0x80;
      c.A = c.A >> 1 | old;
      set_Z(!c.A);
      break;
  }

  set_H(0);
  set_N(0);
}

static void SRL(unsigned char reg) {
  unsigned char t;

  switch (reg) {
    case 0: /* B */
      set_C(c.B & 1);
      c.B = c.B >> 1;
      set_Z(!c.B);
      break;
    case 1: /* C */
      set_C(c.C & 1);
      c.C = c.C >> 1;
      set_Z(!c.C);
      break;
    case 2: /* D */
      set_C(c.D & 1);
      c.D = c.D >> 1;
      set_Z(!c.D);
      break;
    case 3: /* E */
      set_C(c.E & 1);
      c.E = c.E >> 1;
      set_Z(!c.E);
      break;
    case 4: /* H */
      set_C(c.H & 1);
      c.H = c.H >> 1;
      set_Z(!c.H);
      break;
    case 5: /* L */
      set_C(c.L & 1);
      c.L = c.L >> 1;
      set_Z(!c.L);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      set_C(t & 1);
      t = t >> 1;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      c.cycles += 2;
      break;
    case 7: /* A */
      set_C(c.A & 1);
      c.A = c.A >> 1;
      set_Z(!c.A);
      break;
  }

  set_H(0);
  set_N(0);
}

static void SWAP(unsigned char reg) {
  unsigned char t;

  switch (reg) {
    case 0: /* B */
      c.B = ((c.B & 0xF) << 4) | ((c.B & 0xF0) >> 4);
      c.F = (!c.B) << 7;
      break;
    case 1: /* C */
      c.C = ((c.C & 0xF) << 4) | ((c.C & 0xF0) >> 4);
      c.F = (!c.C) << 7;
      break;
    case 2: /* D */
      c.D = ((c.D & 0xF) << 4) | ((c.D & 0xF0) >> 4);
      c.F = (!c.D) << 7;
      break;
    case 3: /* E */
      c.E = ((c.E & 0xF) << 4) | ((c.E & 0xF0) >> 4);
      c.F = (!c.E) << 7;
      break;
    case 4: /* H */
      c.H = ((c.H & 0xF) << 4) | ((c.H & 0xF0) >> 4);
      c.F = (!c.H) << 7;
      break;
    case 5: /* L */
      c.L = ((c.L & 0xF) << 4) | ((c.L & 0xF0) >> 4);
      c.F = (!c.L) << 7;
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      t = ((t & 0xF) << 4) | ((t & 0xF0) >> 4);
      mem_write_byte(get_HL(), t);
      c.F = (!t) << 7;
      c.cycles += 2;
      break;
    case 7: /* A */
      c.A = ((c.A & 0xF) << 4) | ((c.A & 0xF0) >> 4);
      c.F = (!c.A) << 7;
      break;
  }
}

static void gbCpuBit(unsigned char bit, unsigned char reg) {
  unsigned char t, f = 0 /* Make GCC happy */;

  switch (reg) {
    case 0: /* B */
      f = !(c.B & bit);
      break;
    case 1: /* C */
      f = !(c.C & bit);
      break;
    case 2: /* D */
      f = !(c.D & bit);
      break;
    case 3: /* E */
      f = !(c.E & bit);
      break;
    case 4: /* H */
      f = !(c.H & bit);
      break;
    case 5: /* L */
      f = !(c.L & bit);
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      f = !(t & bit);
      c.cycles += 1;
      break;
    case 7: /* A */
      f = !(c.A & bit);
      break;
  }

  set_Z(f);
  set_N(0);
  set_H(1);
}

static void RES(unsigned char bit, unsigned char reg) {
  unsigned char t;

  switch (reg) {
    case 0: /* B */
      c.B &= ~bit;
      break;
    case 1: /* C */
      c.C &= ~bit;
      break;
    case 2: /* D */
      c.D &= ~bit;
      break;
    case 3: /* E */
      c.E &= ~bit;
      break;
    case 4: /* H */
      c.H &= ~bit;
      break;
    case 5: /* L */
      c.L &= ~bit;
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      t &= ~bit;
      mem_write_byte(get_HL(), t);
      c.cycles += 2;
      break;
    case 7: /* A */
      c.A &= ~bit;
      break;
  }
}

static void SET(unsigned char bit, unsigned char reg) {
  unsigned char t;

  switch (reg) {
    case 0: /* B */
      c.B |= bit;
      break;
    case 1: /* C */
      c.C |= bit;
      break;
    case 2: /* D */
      c.D |= bit;
      break;
    case 3: /* E */
      c.E |= bit;
      break;
    case 4: /* H */
      c.H |= bit;
      break;
    case 5: /* L */
      c.L |= bit;
      break;
    case 6: /* (HL) */
      t = mem_get_byte(get_HL());
      t |= bit;
      mem_write_byte(get_HL(), t);
      c.cycles += 2;
      break;
    case 7: /* A */
      c.A |= bit;
      break;
  }
}

/*
00000xxx = RLC xxx
00001xxx = RRC xxx
00010xxx = RL xxx
00011xxx = RR xxx
00100xxx = SLA xxx
00101xxx = SRA xxx
00110xxx = SWAP xxx
00111xxx = SRL xxx
01yyyxxx = gbCpuBit yyy, xxx
10yyyxxx = RES yyy, xxx
11yyyxxx = SET yyy, xxx
*/
static void decode_CB(unsigned char t) {
  unsigned char reg, opcode, bit;
  void (*f[])(unsigned char) = {RLC, RRC, RL, RR, SLA, SRA, SWAP, SRL};
  void (*f2[])(unsigned char, unsigned char) = {gbCpuBit, RES, SET};

  reg = t & 7;
  opcode = t >> 3;
  if (opcode < 8) {
    f[opcode](reg);
    return;
  }

  bit = opcode & 7;
  opcode >>= 3;
  f2[opcode - 1](1 << bit, reg);
}

void cpu_interrupt(unsigned short vector) {
  halted = 0;

  c.SP -= 2;
  mem_write_word(c.SP, c.PC);
  c.PC = vector;
  interrupt_disable();
}

unsigned int cpu_get_cycles(void) { return c.cycles; }

unsigned short cpu_get_pc() { return c.PC; }

void cpu_print_debug(void) {
  printf("%04X: %02X\n", c.PC, mem_get_byte(c.PC));
  printf(
      "\tAF: %02X%02X, BC: %02X%02X, DE: %02X%02X, HL: %02X%02X SP: %04X, "
      "cycles %d\n",
      c.A, c.F, c.B, c.C, c.D, c.E, c.H, c.L, c.SP, c.cycles);
}

unsigned int cpu_cycle(void) {
  unsigned char b, t;
  unsigned short s;
  unsigned int i;

  if (halted) {
    c.cycles += 1;
    return c.cycles;
  }

  if (interrupt_flush()) {
    halted = 0;
  }

  b = mem_get_byte(c.PC);

#ifdef EBUG
//  if(c.PC == 0x2F38 && c.cycles > 10000000)
//  if(c.PC == 0xff87 && c.cycles > 14000000)
//    is_debugged = 0;
#endif
  if (is_debugged) {
    cpu_print_debug();
  }

  switch (b) {
    case 0x00: /* NOP */
      c.PC++;
      c.cycles += 1;
      break;
    case 0x01: /* LD BC, imm16 */
      s = mem_get_word(c.PC + 1);
      set_BC(s);
      c.PC += 3;
      c.cycles += 3;
      break;
    case 0x02: /* LD (BC), A */
      mem_write_byte(get_BC(), c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x03: /* INC BC */
      set_BC(get_BC() + 1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x04: /* INC B */
      set_H((c.B & 0xF) == 0xF);
      c.B++;
      set_Z(!c.B);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x05: /* DEC B */
      c.B--;
      set_Z(!c.B);
      set_N(1);
      set_H((c.B & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x06: /* LD B, imm8 */
      c.B = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x07: /* RLCA */
      RLC(7);
      set_Z(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x08: /* LD (imm16), SP */
      mem_write_word(mem_get_word(c.PC + 1), c.SP);
      c.PC += 3;
      c.cycles += 5;
      break;
    case 0x09: /* ADD HL, BC */
      i = get_HL() + get_BC();
      set_N(0);
      set_C(i >= 0x10000);
      set_H((i & 0xFFF) < (get_HL() & 0xFFF));
      set_HL(i & 0xFFFF);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x0A: /* LD A, (BC) */
      c.A = mem_get_byte(get_BC());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x0B: /* DEC BC */
      s = get_BC();
      s--;
      set_BC(s);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x0C: /* INC C */
      set_H((c.C & 0xF) == 0xF);
      c.C++;
      set_Z(!c.C);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x0D: /* DEC C */
      set_H((c.C & 0xF) == 0);
      c.C--;
      set_Z(!c.C);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x0E: /* LD C, imm8 */
      c.C = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x0F: /* RRCA */
      RRC(7);
      set_Z(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x11: /* LD DE, imm16 */
      s = mem_get_word(c.PC + 1);
      set_DE(s);
      c.PC += 3;
      c.cycles += 3;
      break;
    case 0x12: /* LD (DE), A */
      mem_write_byte(get_DE(), c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x13: /* INC DE */
      s = get_DE();
      s++;
      set_DE(s);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x14: /* INC D */
      set_H((c.D & 0xF) == 0xF);
      c.D++;
      set_Z(!c.D);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x15: /* DEC D */
      c.D--;
      set_Z(!c.D);
      set_N(1);
      set_H((c.D & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x16: /* LD D, imm8 */
      c.D = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x17: /* RLA */
      RL(7);
      set_Z(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x18: /* JR rel8 */
      c.PC += (signed char)mem_get_byte(c.PC + 1) + 2;
      c.cycles += 3;
      break;
    case 0x19: /* ADD HL, DE */
      i = get_HL() + get_DE();
      set_H((i & 0xFFF) < (get_HL() & 0xFFF));
      set_HL(i);
      set_N(0);
      set_C(i > 0xFFFF);
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0x1A: /* LD A, (DE) */
      c.A = mem_get_byte(get_DE());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x1B: /* DEC DE */
      s = get_DE();
      s--;
      set_DE(s);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x1C: /* INC E */
      set_H((c.E & 0xF) == 0xF);
      c.E++;
      set_Z(!c.E);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x1D: /* DEC E */
      c.E--;
      set_Z(!c.E);
      set_N(1);
      set_H((c.E & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x1E: /* LD E, imm8 */
      c.E = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x1F: /* RR A */
      RR(7);
      set_Z(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x20: /* JR NZ, rel8 */
      if (flag_Z == 0) {
        c.PC += (signed char)mem_get_byte(c.PC + 1) + 2;
        c.cycles += 3;
      } else {
        c.PC += 2;
        c.cycles += 2;
      }
      break;
    case 0x21: /* LD HL, imm16 */
      s = mem_get_word(c.PC + 1);
      set_HL(s);
      c.PC += 3;
      c.cycles += 3;
      break;
    case 0x22: /* LDI (HL), A */
      i = get_HL();
      mem_write_byte(i, c.A);
      i++;
      set_HL(i);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x23: /* INC HL */
      s = get_HL();
      s++;
      set_HL(s);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x24: /* INC H */
      c.H++;
      set_Z(!c.H);
      set_H((c.H & 0xF) == 0);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x25: /* DEC H */
      c.H--;
      set_Z(!c.H);
      set_N(1);
      set_H((c.H & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x26: /* LD H, imm8 */
      c.H = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x27: /* DAA */
      s = c.A;

      if (flag_N) {
        if (flag_H) s = (s - 0x06) & 0xFF;
        if (flag_C) s -= 0x60;
      } else {
        if (flag_H || (s & 0xF) > 9) s += 0x06;
        if (flag_C || s > 0x9F) s += 0x60;
      }

      c.A = s;
      set_H(0);
      set_Z(!c.A);
      if (s >= 0x100) set_C(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x28: /* JR Z, rel8 */
      if (flag_Z == 1) {
        c.PC += (signed char)mem_get_byte(c.PC + 1) + 2;
        c.cycles += 3;
      } else {
        c.PC += 2;
        c.cycles += 2;
      }
      break;
    case 0x29: /* ADD HL, HL */
      i = get_HL() * 2;
      set_H((i & 0x7FF) < (get_HL() & 0x7FF));
      set_C(i > 0xFFFF);
      set_HL(i);
      set_N(0);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x2A: /* LDI A, (HL) */
      s = get_HL();
      c.A = mem_get_byte(s);
      set_HL(s + 1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x2B: /* DEC HL */
      set_HL(get_HL() - 1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x2C: /* INC L */
      c.L++;
      set_Z(!c.L);
      set_N(0);
      set_H((c.L & 0xF) == 0x00);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x2D: /* DEC L */
      c.L--;
      set_Z(!c.L);
      set_N(1);
      set_H((c.L & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x2E: /* LD L, imm8 */
      c.L = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x2F: /* CPL */
      c.A = ~c.A;
      set_N(1);
      set_H(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x30: /* JR NC, rel8 */
      if (flag_C == 0) {
        c.PC += (signed char)mem_get_byte(c.PC + 1) + 2;
        c.cycles += 3;
      } else {
        c.PC += 2;
        c.cycles += 2;
      }
      break;
    case 0x31: /* LD SP, imm16 */
      c.SP = mem_get_word(c.PC + 1);
      c.PC += 3;
      c.cycles += 3;
      break;
    case 0x32: /* LDD (HL), A */
      i = get_HL();
      mem_write_byte(i, c.A);
      set_HL(i - 1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x33: /* INC SP */
      c.SP++;
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x34: /* INC (HL) */
      t = mem_get_byte(get_HL());
      t++;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      set_N(0);
      set_H((t & 0xF) == 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x35: /* DEC (HL) */
      t = mem_get_byte(get_HL());
      t--;
      mem_write_byte(get_HL(), t);
      set_Z(!t);
      set_N(1);
      set_H((t & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x36: /* LD (HL), imm8 */
      t = mem_get_byte(c.PC + 1);
      mem_write_byte(get_HL(), t);
      c.PC += 2;
      c.cycles += 3;
      break;
    case 0x37: /* SCF */
      set_N(0);
      set_H(0);
      set_C(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x38: /* JR C, rel8 */
      if (flag_C == 1) {
        c.PC += (signed char)mem_get_byte(c.PC + 1) + 2;
        c.cycles += 3;
      } else {
        c.PC += 2;
        c.cycles += 2;
      }
      break;
    case 0x39: /* ADD HL, SP */
      i = get_HL() + c.SP;
      set_H((i & 0x7FF) < (get_HL() & 0x7FF));
      set_C(i > 0xFFFF);
      set_N(0);
      set_HL(i);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x3A: /* LDD A, (HL) */
      c.A = mem_get_byte(get_HL());
      set_HL(get_HL() - 1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x3B: /* DEC SP */
      c.SP--;
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x3C: /* INC A */
      c.A++;
      set_Z(!c.A);
      set_H((c.A & 0xF) == 0);
      set_N(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x3D: /* DEC A */
      c.A--;
      set_Z(!c.A);
      set_N(1);
      set_H((c.A & 0xF) == 0xF);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x3E: /* LD A, imm8 */
      c.A = mem_get_byte(c.PC + 1);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0x3F: /* CCF */
      set_N(0);
      set_H(0);
      set_C(!flag_C);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x40: /* LD B, B */
      c.B = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x41: /* LD B, C */
      c.B = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x42: /* LD B, D */
      c.B = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x43: /* LD B, E */
      c.B = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x44: /* LD B, H */
      c.B = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x45: /* LD B, L */
      c.B = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x46: /* LD B, (HL) */
      c.B = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x47: /* LD B, A */
      c.B = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x48: /* LD C, B */
      c.C = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x49: /* LD C, C */
      c.C = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x4A: /* LD C, D */
      c.C = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x4B: /* LD C, E */
      c.C = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x4C: /* LD C, H */
      c.C = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x4D: /* LD C, L */
      c.C = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x4E: /* LD C, (HL) */
      c.C = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x4F: /* LD C, A */
      c.C = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x50: /* LD D, B */
      c.D = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x51: /* LD D, C */
      c.D = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x52: /* LD D, D */
      c.D = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x53: /* LD D, E */
      c.D = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x54: /* LD D, H */
      c.D = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x55: /* LD D, L */
      c.D = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x56: /* LD D, (HL) */
      c.D = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x57: /* LD D, A */
      c.D = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x58: /* LD E, B */
      c.E = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x59: /* LD E, C */
      c.E = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x5A: /* LD E, D */
      c.E = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x5B: /* LD E, E */
      c.E = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x5C: /* LD E, H */
      c.E = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x5D: /* LD E, L */
      c.E = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x5E: /* LD E, (HL) */
      c.E = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x5F: /* LD E, A */
      c.E = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x60: /* LD H, B */
      c.H = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x61: /* LD H, C */
      c.H = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x62: /* LD H, D */
      c.H = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x63: /* LD H, E */
      c.H = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x64: /* LD H, H */
      c.H = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x65: /* LD H, L */
      c.H = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x66: /* LD H, (HL) */
      c.H = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x67: /* LD H, A */
      c.H = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x68: /* LD L, B */
      c.L = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x69: /* LD L, C */
      c.L = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x6A: /* LD L, D */
      c.L = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x6B: /* LD L, E */
      c.L = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x6C: /* LD L, H */
      c.L = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x6D: /* LD L, L */
      c.L = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x6E: /* LD L, (HL) */
      c.L = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x6F: /* LD L, A */
      c.L = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x70: /* LD (HL), B */
      mem_write_byte(get_HL(), c.B);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x71: /* LD (HL), C */
      mem_write_byte(get_HL(), c.C);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x72: /* LD (HL), D */
      mem_write_byte(get_HL(), c.D);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x73: /* LD (HL), E */
      mem_write_byte(get_HL(), c.E);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x74: /* LD (HL), H */
      mem_write_byte(get_HL(), c.H);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x75: /* LD (HL), L */
      mem_write_byte(get_HL(), c.L);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x76: /* HALT */
      halted = 1;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x77: /* LD (HL), A */
      mem_write_byte(get_HL(), c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x78: /* LD A, B */
      c.A = c.B;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x79: /* LD A, C */
      c.A = c.C;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x7A: /* LD A, D */
      c.A = c.D;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x7B: /* LD A, E */
      c.A = c.E;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x7C: /* LD A, H */
      c.A = c.H;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x7D: /* LD A, L */
      c.A = c.L;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x7E: /* LD A, (HL) */
      c.A = mem_get_byte(get_HL());
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x7F: /* LD A, A */
      c.A = c.A;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x80: /* ADD B */
      i = c.A + c.B;
      set_H((c.A & 0xF) + (c.B & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x81: /* ADD C */
      i = c.A + c.C;
      set_H((c.A & 0xF) + (c.C & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x82: /* ADD D */
      i = c.A + c.D;
      set_H((c.A & 0xF) + (c.D & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x83: /* ADD E */
      i = c.A + c.E;
      set_H((c.A & 0xF) + (c.E & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x84: /* ADD H */
      i = c.A + c.H;
      set_H((c.A & 0xF) + (c.H & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x85: /* ADD L */
      i = c.A + c.L;
      set_H((c.A & 0xF) + (c.L & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x86: /* ADD (HL) */
      i = c.A + mem_get_byte(get_HL());
      set_H((i & 0xF) < (c.A & 0xF));
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x87: /* ADD A */
      i = c.A + c.A;
      set_H((c.A & 0xF) + (c.A & 0xF) > 0xF);
      set_C(i > 0xFF);
      set_N(0);
      c.A = i;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x88: /* ADC B */
      i = c.A + c.B + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.B & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.B + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x89: /* ADC C */
      i = c.A + c.C + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.C & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.C + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x8A: /* ADC D */
      i = c.A + c.D + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.D & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.D + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x8B: /* ADC E */
      i = c.A + c.E + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.E & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.E + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x8C: /* ADC H */
      i = c.A + c.H + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.H & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.H + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x8D: /* ADC L */
      i = c.A + c.L + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.L & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.L + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x8E: /* ADC (HL) */
      t = mem_get_byte(get_HL());
      i = c.A + t + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (t & 0xF) + flag_C) >= 0x10);
      c.A = c.A + t + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x8F: /* ADC A */
      i = c.A + c.A + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (c.A & 0xF) + flag_C) >= 0x10);
      c.A = c.A + c.A + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x90: /* SUB B */
      set_C((c.A - c.B) < 0);
      set_H(((c.A - c.B) & 0xF) > (c.A & 0xF));
      c.A -= c.B;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x91: /* SUB C */
      set_C((c.A - c.C) < 0);
      set_H(((c.A - c.C) & 0xF) > (c.A & 0xF));
      c.A -= c.C;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x92: /* SUB D */
      set_C((c.A - c.D) < 0);
      set_H(((c.A - c.D) & 0xF) > (c.A & 0xF));
      c.A -= c.D;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x93: /* SUB E */
      set_C((c.A - c.E) < 0);
      set_H(((c.A - c.E) & 0xF) > (c.A & 0xF));
      c.A -= c.E;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x94: /* SUB H */
      set_C((c.A - c.H) < 0);
      set_H(((c.A - c.H) & 0xF) > (c.A & 0xF));
      c.A -= c.H;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x95: /* SUB L */
      set_C((c.A - c.L) < 0);
      set_H(((c.A - c.L) & 0xF) > (c.A & 0xF));
      c.A -= c.L;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x96: /* SUB (HL) */
      t = mem_get_byte(get_HL());
      set_C((c.A - t) < 0);
      set_H(((c.A - t) & 0xF) > (c.A & 0xF));
      c.A -= t;
      set_Z(!c.A);
      set_N(1);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x97: /* SUB A */
      set_C(0);
      set_H(0);
      c.A = 0;
      set_Z(1);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x98: /* SBC B */
      t = flag_C + c.B;
      set_H(((c.A & 0xF) - (c.B & 0xF) - flag_C) < 0);
      set_C((c.A - c.B - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x99: /* SBC C */
      t = flag_C + c.C;
      set_H(((c.A & 0xF) - (c.C & 0xF) - flag_C) < 0);
      set_C((c.A - c.C - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x9A: /* SBC D */
      t = flag_C + c.D;
      set_H(((c.A & 0xF) - (c.D & 0xF) - flag_C) < 0);
      set_C((c.A - c.D - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x9B: /* SBC E */
      t = flag_C + c.E;
      set_H(((c.A & 0xF) - (c.E & 0xF) - flag_C) < 0);
      set_C((c.A - c.E - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x9C: /* SBC H */
      t = flag_C + c.H;
      set_H(((c.A & 0xF) - (c.H & 0xF) - flag_C) < 0);
      set_C((c.A - c.H - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x9D: /* SBC L */
      t = flag_C + c.L;
      set_H(((c.A & 0xF) - (c.L & 0xF) - flag_C) < 0);
      set_C((c.A - c.L - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0x9E: /* SBC (HL) */
      t = mem_get_byte(get_HL());
      b = flag_C + t;
      set_H(((c.A & 0xF) - (t & 0xF) - flag_C) < 0);
      set_C((c.A - t - flag_C) < 0);
      set_N(1);
      c.A -= b;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0x9F: /* SBC A */
      t = flag_C + c.A;
      set_H(((c.A & 0xF) - (c.A & 0xF) - flag_C) < 0);
      set_C((c.A - c.A - flag_C) < 0);
      set_N(1);
      c.A -= t;
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA0: /* AND B */
      c.A &= c.B;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA1: /* AND C */
      c.A &= c.C;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA2: /* AND D */
      c.A &= c.D;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA3: /* AND E */
      c.A &= c.E;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA4: /* AND H */
      c.A &= c.H;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA5: /* AND L */
      c.A &= c.L;
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA6: /* AND (HL) */
      c.A &= mem_get_byte(get_HL());
      set_Z(!c.A);
      set_H(1);
      set_N(0);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA7: /* AND A */
      set_H(1);
      set_N(0);
      set_C(0);
      set_Z(!c.A);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA8: /* XOR B */
      c.A ^= c.B;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xA9: /* XOR C */
      c.A ^= c.C;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAA: /* XOR D */
      c.A ^= c.D;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAB: /* XOR E */
      c.A ^= c.E;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAC: /* XOR H */
      c.A ^= c.H;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAD: /* XOR L */
      c.A ^= c.L;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAE: /* XOR (HL) */
      c.A ^= mem_get_byte(get_HL());
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xAF: /* XOR A */
      c.A = 0;
      c.F = 0x80;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB0: /* OR B */
      c.A |= c.B;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB1: /* OR C */
      c.A |= c.C;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB2: /* OR D */
      c.A |= c.D;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB3: /* OR E */
      c.A |= c.E;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB4: /* OR H */
      c.A |= c.H;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB5: /* OR L */
      c.A |= c.L;
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB6: /* OR (HL) */
      c.A |= mem_get_byte(get_HL());
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0xB7: /* OR A */
      c.F = (!c.A) << 7;
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB8: /* CP B */
      set_C((c.A - c.B) < 0);
      set_H(((c.A - c.B) & 0xF) > (c.A & 0xF));
      set_Z(c.A == c.B);
      set_N(1);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xB9: /* CP C */
      set_Z(c.A == c.C);
      set_H(((c.A - c.C) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - c.C) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBA: /* CP D */
      set_Z(c.A == c.D);
      set_H(((c.A - c.D) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - c.D) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBB: /* CP E */
      set_Z(c.A == c.E);
      set_H(((c.A - c.E) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - c.E) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBC: /* CP H */
      set_Z(c.A == c.H);
      set_H(((c.A - c.H) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - c.H) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBD: /* CP L */
      set_Z(c.A == c.L);
      set_H(((c.A - c.L) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - c.L) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBE: /* CP (HL) */
      t = mem_get_byte(get_HL());
      set_Z(c.A == t);
      set_H(((c.A - t) & 0xF) > (c.A & 0xF));
      set_N(1);
      set_C((c.A - t) < 0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xBF: /* CP A */
      set_Z(1);
      set_H(0);
      set_N(1);
      set_C(0);
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xC0: /* RET NZ */
      if (!flag_Z) {
        c.PC = mem_get_word(c.SP);
        c.SP += 2;
        c.cycles += 3;
      } else {
        c.PC += 1;
        c.cycles += 1;
      }
      break;
    case 0xC1: /* POP BC */
      s = mem_get_word(c.SP);
      set_BC(s);
      c.SP += 2;
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xC2: /* JP NZ, mem16 */
      if (flag_Z == 0) {
        c.PC = mem_get_word(c.PC + 1);
      } else {
        c.PC += 3;
      }
      c.cycles += 3;
      break;
    case 0xC3: /* JP imm16 */
      c.PC = mem_get_word(c.PC + 1);
      c.cycles += 4;
      break;
    case 0xC4: /* CALL NZ, imm16 */
      if (flag_Z == 0) {
        c.SP -= 2;
        mem_write_word(c.SP, c.PC + 3);
        c.PC = mem_get_word(c.PC + 1);
        c.cycles += 6;
      } else {
        c.PC += 3;
        c.cycles += 3;
      }
      break;
    case 0xC5: /* PUSH BC */
      c.SP -= 2;
      mem_write_word(c.SP, get_BC());
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xC6: /* ADD A, imm8 */
      t = mem_get_byte(c.PC + 1);
      set_C((c.A + t) >= 0x100);
      set_H(((c.A + t) & 0xF) < (c.A & 0xF));
      c.A += t;
      set_N(0);
      set_Z(!c.A);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xC7: /* RST 00 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0;
      c.cycles += 3;
      break;
    case 0xC8: /* RET Z */
      if (flag_Z == 1) {
        c.PC = mem_get_word(c.SP);
        c.SP += 2;
        c.cycles += 3;
      } else {
        c.PC += 1;
        c.cycles += 1;
      }
      break;
    case 0xC9: /* RET */
      c.PC = mem_get_word(c.SP);
      c.SP += 2;
      c.cycles += 3;
      break;
    case 0xCA: /* JP z, mem16 */
      if (flag_Z == 1) {
        c.PC = mem_get_word(c.PC + 1);
      } else {
        c.PC += 3;
      }
      c.cycles += 3;
      break;
    case 0xCB: /* RLC/RRC/RL/RR/SLA/SRA/SWAP/SRL/gbCpuBit/RES/SET */
      decode_CB(mem_get_byte(c.PC + 1));
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xCC: /* CALL Z, imm16 */
      if (flag_Z == 1) {
        c.SP -= 2;
        mem_write_word(c.SP, c.PC + 3);
        c.PC = mem_get_word(c.PC + 1);
        c.cycles += 6;
      } else {
        c.PC += 3;
        c.cycles += 3;
      }
      break;
    case 0xCD: /* call imm16 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 3);
      c.PC = mem_get_word(c.PC + 1);
      c.cycles += 6;
      break;
    case 0xCE: /* ADC a, imm8 */
      t = mem_get_byte(c.PC + 1);
      i = c.A + t + flag_C >= 0x100;
      set_N(0);
      set_H(((c.A & 0xF) + (t & 0xF) + flag_C) >= 0x10);
      c.A = c.A + t + flag_C;
      set_C(i);
      set_Z(!c.A);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xCF: /* RST 08 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x0008;
      c.cycles += 4;
      break;
    case 0xD0: /* RET NC */
      if (flag_C == 0) {
        c.PC = mem_get_word(c.SP);
        c.SP += 2;
        c.cycles += 3;
      } else {
        c.PC += 1;
        c.cycles += 1;
      }
      break;
    case 0xD1: /* POP DE */
      s = mem_get_word(c.SP);
      set_DE(s);
      c.SP += 2;
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xD2: /* JP NC, mem16 */
      if (flag_C == 0) {
        c.PC = mem_get_word(c.PC + 1);
      } else {
        c.PC += 3;
      }
      c.cycles += 3;
      break;
    case 0xD4: /* CALL NC, mem16 */
      if (flag_C == 0) {
        c.SP -= 2;
        mem_write_word(c.SP, c.PC + 3);
        c.PC = mem_get_word(c.PC + 1);
        c.cycles += 6;
      } else {
        c.PC += 3;
        c.cycles += 3;
      }
      break;
    case 0xD5: /* PUSH DE */
      c.SP -= 2;
      mem_write_word(c.SP, get_DE());
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xD6: /* SUB A, imm8 */
      t = mem_get_byte(c.PC + 1);
      set_C((c.A - t) < 0);
      set_H(((c.A - t) & 0xF) > (c.A & 0xF));
      c.A -= t;
      set_N(1);
      set_Z(!c.A);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xD7: /* RST 10 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x0010;
      c.cycles += 4;
      break;
    case 0xD8: /* RET C */
      if (flag_C == 1) {
        c.PC = mem_get_word(c.SP);
        c.SP += 2;
        c.cycles += 3;
      } else {
        c.PC += 1;
        c.cycles += 1;
      }
      break;
    case 0xDA: /* JP C, mem16 */
      if (flag_C) {
        c.PC = mem_get_word(c.PC + 1);
      } else {
        c.PC += 3;
      }
      c.cycles += 3;
      break;
    case 0xDC: /* CALL C, mem16 */
      if (flag_C == 1) {
        c.SP -= 2;
        mem_write_word(c.SP, c.PC + 3);
        c.PC = mem_get_word(c.PC + 1);
        c.cycles += 6;
      } else {
        c.PC += 3;
        c.cycles += 3;
      }
      break;
    case 0xD9: /* RETI */
      c.PC = mem_get_word(c.SP);
      c.SP += 2;
      c.cycles += 4;
      interrupt_enable();
      break;
    case 0xDE: /* SBC A, imm8 */
      t = mem_get_byte(c.PC + 1);
      b = flag_C;
      set_H(((t & 0xF) + flag_C) > (c.A & 0xF));
      set_C(t + flag_C > c.A);
      set_N(1);
      c.A -= (b + t);
      set_Z(!c.A);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xDF: /* RST 18 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x0018;
      c.cycles += 3;
      break;
    case 0xE0: /* LD (FF00 + imm8), A */
      t = mem_get_byte(c.PC + 1);
      mem_write_byte(0xFF00 + t, c.A);
      c.PC += 2;
      c.cycles += 3;
      break;
    case 0xE1: /* POP HL */
      i = mem_get_word(c.SP);
      set_HL(i);
      c.SP += 2;
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xE2: /* LD (FF00 + C), A */
      s = 0xFF00 + c.C;
      mem_write_byte(s, c.A);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0xE5: /* PUSH HL */
      c.SP -= 2;
      mem_write_word(c.SP, get_HL());
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xE6: /* AND A, imm8 */
      t = mem_get_byte(c.PC + 1);
      set_N(0);
      set_H(1);
      set_C(0);
      c.A = t & c.A;
      set_Z(!c.A);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xE7: /* RST 20 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x20;
      c.cycles += 4;
      break;
    case 0xE8: /* ADD SP, imm8 */
      i = mem_get_byte(c.PC + 1);
      set_Z(0);
      set_N(0);
      set_C(((c.SP + i) & 0xFF) < (c.SP & 0xFF));
      set_H(((c.SP + i) & 0xF) < (c.SP & 0xF));
      c.SP = c.SP + (signed char)i;
      c.PC += 2;
      c.cycles += 4;
      break;
    case 0xE9: /* JP HL */
      c.PC = get_HL();
      c.cycles += 1;
      break;
    case 0xEA: /* LD (mem16), a */
      s = mem_get_word(c.PC + 1);
      mem_write_byte(s, c.A);
      c.PC += 3;
      c.cycles += 4;
      break;
    case 0xEE: /* XOR A, imm8 */
      c.A ^= mem_get_byte(c.PC + 1);
      c.F = (!c.A) << 7;
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xEF: /* RST 28 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x28;
      c.cycles += 4;
      break;
    case 0xF0: /* LD A, (FF00 + imm8) */
      t = mem_get_byte(c.PC + 1);
      c.A = mem_get_byte(0xFF00 + t);
      c.PC += 2;
      c.cycles += 3;
      break;
    case 0xF1: /* POP AF */
      s = mem_get_word(c.SP);
      set_AF(s & 0xFFF0);
      c.SP += 2;
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xF2: /* LD A, (FF00 + c) */
      c.A = mem_get_byte(0xFF00 + c.C);
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0xF3: /* DI */
      c.PC += 1;
      c.cycles += 1;
      interrupt_disable();
      break;
    case 0xF5: /* PUSH AF */
      c.SP -= 2;
      mem_write_word(c.SP, get_AF());
      c.PC += 1;
      c.cycles += 3;
      break;
    case 0xF6: /* OR A, imm8 */
      c.A |= mem_get_byte(c.PC + 1);
      c.F = (!c.A) << 7;
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xF7: /* RST 30 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x30;
      c.cycles += 4;
      break;
    case 0xF8: /* LD HL, SP + imm8 */
      i = mem_get_byte(c.PC + 1);
      set_N(0);
      set_Z(0);
      set_C(((c.SP + i) & 0xFF) < (c.SP & 0xFF));
      set_H(((c.SP + i) & 0xF) < (c.SP & 0xF));
      set_HL(c.SP + (signed char)i);
      c.PC += 2;
      c.cycles += 3;
      break;
    case 0xF9: /* LD SP, HL */
      c.SP = get_HL();
      c.PC += 1;
      c.cycles += 2;
      break;
    case 0xFA: /* LD A, (mem16) */
      s = mem_get_word(c.PC + 1);
      c.A = mem_get_byte(s);
      c.PC += 3;
      c.cycles += 4;
      break;
    case 0xFB: /* EI */
      interrupt_enable();
      //      printf("Interrupts enabled, IE: %02x\n",
      // interrupt_get_mask());
      c.PC += 1;
      c.cycles += 1;
      break;
    case 0xFE: /* CP a, imm8 */
      t = mem_get_byte(c.PC + 1);
      set_Z(c.A == t);
      set_N(1);
      set_H(((c.A - t) & 0xF) > (c.A & 0xF));
      set_C(c.A < t);
      c.PC += 2;
      c.cycles += 2;
      break;
    case 0xFF: /* RST 38 */
      c.SP -= 2;
      mem_write_word(c.SP, c.PC + 1);
      c.PC = 0x0038;
      c.cycles += 4;
      break;
    default:
      printf("Unhandled opcode %02X at %04X\n", b, c.PC);
      printf("cycles: %d\n", c.cycles);
      return 0;
      break;
  }

  return c.cycles;
}



// interrupt
// If INTER_MODULE_OPT macro is defined,
// this file is included into cpu.cpp
// to make inter module optimizations possible
#ifndef INTER_MODULE_OPT



static int enabled;
static int pending;

/* Pending interrupt flags */
static unsigned int vblank;
static unsigned int lcdstat;
static unsigned int timer;
static unsigned int serial;
static unsigned int joypad;

/* Interrupt masks */
static unsigned int vblank_masked = 1;
static unsigned int lcdstat_masked = 1;
static unsigned int timer_masked = 1;
static unsigned int serial_masked = 1;
static unsigned int joypad_masked = 1;

/* Returns true if the cpu should be unhalted */
int interrupt_flush(void) {
  /* Flush the highest priority interrupt and/or resume the cpu */
  if (pending == 2) {
    pending--;
    return 0;
  }

  pending = 0;

  /* There's a pending interrupt but interrupts are disabled, just resume the
   * cpu */
  if (!enabled && ((vblank && !vblank_masked) || (lcdstat && !lcdstat_masked) ||
                   (timer && !timer_masked) || (serial && !serial_masked) ||
                   (joypad && !joypad_masked)))
    return 1;

  /* Interrupts are enabled - Check if any need to fire */
  if (vblank && !vblank_masked) {
    vblank = 0;
    cpu_interrupt(0x40);
  } else if (lcdstat && !lcdstat_masked) {
    lcdstat = 0;
    cpu_interrupt(0x48);
  } else if (timer && !timer_masked) {
    timer = 0;
    cpu_interrupt(0x50);
  } else if (serial && !serial_masked) {
    serial = 0;
    cpu_interrupt(0x58);
  } else if (joypad && !joypad_masked) {
    joypad = 0;
    cpu_interrupt(0x60);
  }

  return 0;
}

void interrupt_enable(void) {
  enabled = 1;
  pending = 2;
}

void interrupt_disable(void) { enabled = 0; }

void interrupt(unsigned int n) {
  /* Add this interrupt to pending queue */
  switch (n) {
    case INTR_VBLANK:
      vblank = 1;
      break;
    case INTR_LCDSTAT:
      lcdstat = 1;
      break;
    case INTR_TIMER:
      timer = 1;
      break;
    case INTR_SERIAL:
      serial = 1;
      break;
    case INTR_JOYPAD:
      joypad = 1;
      break;
  }

  /* If interrupts are already enabled, flush one now, otherwise wait for
   * interrupts to be re-enabled.
   */
  if (enabled) interrupt_flush();
}

unsigned char interrupt_get_IF(void) {
  unsigned char mask = 0xE0;

  mask |= (vblank << 0);
  mask |= (lcdstat << 1);
  mask |= (timer << 2);
  mask |= (serial << 3);
  mask |= (joypad << 4);

  return mask;
}

void interrupt_set_IF(unsigned char mask) {
  //  printf("IF set to %02x\n", mask);
  vblank = !!(mask & 0x01);
  lcdstat = !!(mask & 0x02);
  timer = !!(mask & 0x04);
  serial = !!(mask & 0x08);
  joypad = !!(mask & 0x10);

  if (enabled && mask) pending = 1;
}

unsigned char interrupt_get_mask(void) {
  unsigned char mask = 0;

  mask |= (!vblank_masked << 0);
  mask |= (!lcdstat_masked << 1);
  mask |= (!timer_masked << 2);
  mask |= (!serial_masked << 3);
  mask |= (!joypad_masked << 4);

  return mask;
}

void interrupt_set_mask(unsigned char mask) {
  vblank_masked = !(mask & 0x01);
  lcdstat_masked = !(mask & 0x02);
  timer_masked = !(mask & 0x04);
  serial_masked = !(mask & 0x08);
  joypad_masked = !(mask & 0x10);
}

#endif  // INTER_MODULE_OPT


// mem
// If INTER_MODULE_OPT macro is defined,
// this file is included into cpu.cpp
// to make inter module optimizations possible
#ifndef INTER_MODULE_OPT


#include <stdlib.h>
#include <string.h>


static uint8_t *gbBanks[4]{};
static inline uint8_t& gbByte(uint16_t address) {
  return gbBanks[address >> 14][address & 0x3fff];
}
static File gbRomFile;
static bool gbCardOpen, gbReadError;
static unsigned gbRomCount, gbCartType, gbRamBytes;
static unsigned gbLow=1, gbHigh, gbMode;
static bool gbRamEnabled;
static unsigned gbLoaded[2];
static void gbLoadBank(unsigned slot,unsigned bank){
  bank &= gbRomCount-1;
  if(gbReadError || gbLoaded[slot]==bank)return;
  aviBus();
  bool ok=gbRomFile.seek(bank*16384u) && gbRomFile.read(gbBanks[slot],16384)==16384;
  SPI.end();touchBus();
  if(ok)gbLoaded[slot]=bank;
  else {gbReadError=true;memset(gbBanks[slot],0xff,16384);}
}
static void gbBankWrite(unsigned addr,unsigned value){
  if(!gbCartType)return;
  if(addr<0x2000){gbRamEnabled=(value&15)==10;return;}
  if(addr<0x4000){gbLow=value&(gbCartType<=3?31:127);if(!gbLow)gbLow=1;}
  else if(addr<0x6000)gbHigh=value&(gbCartType<=3?3:15);
  else if(gbCartType<=3)gbMode=value&1;
  if(gbCartType<=3){
    gbLoadBank(0,gbMode?gbHigh<<5:0);
    gbLoadBank(1,(gbHigh<<5)|gbLow);
  }else gbLoadBank(1,gbLow);
}
static bool gbRamMapped(unsigned addr){
  return gbRamEnabled && addr-0xa000<gbRamBytes &&
         (gbCartType<=3 ? (!gbMode || !gbHigh) : !gbHigh);
}
static int DMA_pending = 0;
static int joypad_select_buttons, joypad_select_directions;
static uint32_t bank_switches = 0;

uint32_t mem_get_bank_switches() { return bank_switches; }

void mem_bank_switch(unsigned int n) {
  (void)n; // ROM-only cartridges have fixed banks.
  bank_switches++;


}

/* LCD's access to VRAM */


unsigned char mem_get_byte(unsigned short i) {
  unsigned long elapsed;
  unsigned char mask = 0;

  if (DMA_pending && i < 0xFF80) {
    elapsed = cpu_get_cycles() - DMA_pending;
    if (elapsed >= 160)
      DMA_pending = 0;
    else {
      return gbByte(0xFE00 + elapsed);
    }
  }

  if (i >= 0xa000 && i < 0xc000 && !gbRamMapped(i)) return 0xff;
  if (i < 0xFF00) return gbByte(i);

  switch (i) {
    case 0xFF00: /* Joypad */
      if (!joypad_select_buttons) mask = sdl_get_buttons();
      if (!joypad_select_directions) mask = sdl_get_directions();
      return 0xC0 | (0xF ^ mask) |
             (joypad_select_buttons | joypad_select_directions);
      break;
    case 0xFF04:
      return timer_get_div();
      break;
    case 0xFF05:
      return timer_get_counter();
      break;
    case 0xFF06:
      return timer_get_modulo();
      break;
    case 0xFF07:
      return timer_get_tac();
      break;
    case 0xFF0F:
      return interrupt_get_IF();
      break;
    case 0xFF41:
      return lcd_get_stat();
      break;
    case 0xFF44:
      return lcd_get_line();
      break;
    case 0xFF4D: /* GBC speed switch */
      return 0xFF;
      break;
    case 0xFFFF:
      return interrupt_get_mask();
      break;
  }

  return gbByte(i);
}

unsigned short mem_get_word(unsigned short i) {
  unsigned long elapsed;

  if (DMA_pending && i < 0xFF80) {
    elapsed = cpu_get_cycles() - DMA_pending;
    if (elapsed >= 160)
      DMA_pending = 0;
    else {
      return gbByte(0xFE00 + elapsed);
    }
  }
  return mem_get_byte(i) | (mem_get_byte((unsigned short)(i + 1)) << 8);
}

void mem_write_byte(unsigned short d, unsigned char i) {
  if(d<0x8000){gbBankWrite(d,i);return;}
  if(d>=0xa000 && d<0xc000 && !gbRamMapped(d))return;

  switch (d) {
    case 0xFF00: /* Joypad */
      joypad_select_buttons = i & 0x20;
      joypad_select_directions = i & 0x10;
      break;
    case 0xFF01: /* Link port data */
                 //     fprintf(stderr, "%c", i);
      break;
    case 0xFF04:
      timer_set_div(i);
      break;
    case 0xFF05:
      timer_set_counter(i);
      break;
    case 0xFF06:
      timer_set_modulo(i);
      break;
    case 0xFF07:
      timer_set_tac(i);
      break;
    case 0xFF0F:
      interrupt_set_IF(i);
      break;
    case 0xFF40:
      lcd_write_control(i);
      break;
    case 0xFF41:
      lcd_write_stat(i);
      break;
    case 0xFF42:
      lcd_write_scroll_y(i);
      break;
    case 0xFF43:
      lcd_write_scroll_x(i);
      break;
    case 0xFF45:
      lcd_set_ly_compare(i);
      break;
    case 0xFF46: /* OAM DMA */
      /* Copy bytes from i*0x100 to OAM */
      memmove(&gbByte(0xFE00), &gbByte(i * 0x100), 0xA0);
      DMA_pending = cpu_get_cycles();
      break;
    case 0xFF47:
      lcd_write_bg_palette(i);
      break;
    case 0xFF48:
      lcd_write_spr_palette1(i);
      break;
    case 0xFF49:
      lcd_write_spr_palette2(i);
      break;
    case 0xFF4A:
      lcd_set_window_y(i);
      break;
    case 0xFF4B:
      lcd_set_window_x(i);
      break;
    case 0xFFFF:
      interrupt_set_mask(i);
      return;
      break;
  }

  gbByte(d) = i;
}

void mem_write_word(unsigned short d, unsigned short i) {
  mem_write_byte(d,i & 0xff);
  mem_write_byte((unsigned short)(d+1),i >> 8);
}

void gameboy_mem_init(void) {
  DMA_pending = joypad_select_buttons = joypad_select_directions = 0;
  // The ROM is already loaded into the lower half of the address space.
  memset(gbBanks[2], 0, 0x4000);
  memset(gbBanks[3], 0, 0x4000);

  gbByte(0xFF10) = 0x80;
  gbByte(0xFF11) = 0xBF;
  gbByte(0xFF12) = 0xF3;
  gbByte(0xFF14) = 0xBF;
  gbByte(0xFF16) = 0x3F;
  gbByte(0xFF19) = 0xBF;
  gbByte(0xFF1A) = 0x7F;
  gbByte(0xFF1B) = 0xFF;
  gbByte(0xFF1C) = 0x9F;
  gbByte(0xFF1E) = 0xBF;
  gbByte(0xFF20) = 0xFF;
  gbByte(0xFF23) = 0xBF;
  gbByte(0xFF24) = 0x77;
  gbByte(0xFF25) = 0xF3;
  gbByte(0xFF26) = 0xF1;
  gbByte(0xFF40) = 0x91;
  gbByte(0xFF47) = 0xFC;
  gbByte(0xFF48) = 0xFF;
  gbByte(0xFF49) = 0xFF;
}

#endif  // INTER_MODULE_OPT
void gbFree(){for(auto& bank:gbBanks){free(bank);bank=nullptr;}}
bool gbAlloc(){
 for(auto& bank:gbBanks){bank=(uint8_t*)malloc(16384);if(!bank){gbFree();return false;}}
 return true;
}

// timer
// If INTER_MODULE_OPT macro is defined,
// this file is included into cpu.cpp
// to make inter module optimizations possible
#ifndef INTER_MODULE_OPT



static unsigned int prev_time;
static unsigned int elapsed;
static unsigned int ticks;

static unsigned char tac;
static unsigned int gbFrameStarted;
static unsigned int speed;
static unsigned int counter;
static unsigned int divider;
static unsigned int modulo;

void timer_set_div(unsigned char v) {
  (void)v;
  divider = 0;
}

unsigned char timer_get_div(void) { return divider; }

void timer_set_counter(unsigned char v) { counter = v; }

unsigned char timer_get_counter(void) { return counter; }

void timer_set_modulo(unsigned char v) { modulo = v; }

unsigned char timer_get_modulo(void) { return modulo; }

void timer_set_tac(unsigned char v) {
  int speeds[] = {64, 1, 4, 16};
  tac = v;
  gbFrameStarted = v & 4;
  speed = speeds[v & 3];
}

unsigned char timer_get_tac(void) { return tac; }

static void timer_tick(void) {
  /* 1/262144Hz has elapsed */
  ticks++;

  /* Divider updates at 16384Hz */
  if (ticks == 16) {
    divider++;
    ticks = 0;
  }

  if (!gbFrameStarted) return;

  if (ticks == speed) {
    counter++;
    ticks = 0;
  }

  if (counter == 0x100) {
    interrupt(INTR_TIMER);
    counter = modulo;
  }
}

void timer_cycle(unsigned int cycles) {
  if (!cycles) { prev_time = elapsed = ticks = tac = gbFrameStarted = speed = counter = divider = modulo = 0; return; }
  /* The amount of ticks since we last ran */
  unsigned int delta = cycles - prev_time;
  prev_time = cycles;

  elapsed += delta * 4; /* 4 cycles to a timer tick */
  if (elapsed >= 16) {
    timer_tick();
    elapsed -= 16; /* keep track of the time overflow */
  }
}

#endif  // INTER_MODULE_OPT

// lcd

#include <Arduino.h>


static int lcd_line;
static int lcd_ly_compare;

/* LCD STAT */
static int ly_int; /* LYC = LY coincidence interrupt enable */
static int mode2_oam_int;
static int mode1_vblank_int;
static int mode0_hblank_int;
static int ly_int_flag;
static int lcd_mode;

/* LCD Control */
static int lcd_enabled;
static int window_tilemap_select;
static int window_enabled;
static int tilemap_select;
static int bg_tiledata_select;
static int sprite_size;
static int sprites_enabled;
static int bg_enabled;
static int scroll_x, scroll_y;
static int window_x, window_y;

static byte bgpalette[] = {3, 2, 1, 0};
static byte sprpalette1[] = {0, 1, 2, 3};
static byte sprpalette2[] = {0, 1, 2, 3};

struct sprite {
  int y, x, tile, flags;
};

enum { PRIO = 0x80, VFLIP = 0x40, HFLIP = 0x20, PNUM = 0x10 };

unsigned char lcd_get_stat(void) { return (ly_int) << 6 | lcd_mode; }

void lcd_write_bg_palette(unsigned char n) {
  bgpalette[0] = (n >> 0) & 3;
  bgpalette[1] = (n >> 2) & 3;
  bgpalette[2] = (n >> 4) & 3;
  bgpalette[3] = (n >> 6) & 3;
}

void lcd_write_spr_palette1(unsigned char n) {
  sprpalette1[0] = 0;
  sprpalette1[1] = (n >> 2) & 3;
  sprpalette1[2] = (n >> 4) & 3;
  sprpalette1[3] = (n >> 6) & 3;
}

void lcd_write_spr_palette2(unsigned char n) {
  sprpalette2[0] = 0;
  sprpalette2[1] = (n >> 2) & 3;
  sprpalette2[2] = (n >> 4) & 3;
  sprpalette2[3] = (n >> 6) & 3;
}

void lcd_write_scroll_x(unsigned char n) {
  //  printf("x scroll changed to %02x\n", n);
  scroll_x = n;
}

void lcd_write_scroll_y(unsigned char n) { scroll_y = n; }

int lcd_get_line(void) { return lcd_line; }

void lcd_write_stat(unsigned char c) { ly_int = !!(c & 0x40); }

void lcd_write_control(unsigned char c) {
  //  printf("LCDC set to %02x\n", c);
  //  cpu_print_debug();
  bg_enabled = !!(c & 0x01);
  sprites_enabled = !!(c & 0x02);
  sprite_size = !!(c & 0x04);
  tilemap_select = !!(c & 0x08);
  bg_tiledata_select = !!(c & 0x10);
  window_enabled = !!(c & 0x20);
  window_tilemap_select = !!(c & 0x40);
  lcd_enabled = !!(c & 0x80);
}

void lcd_set_ly_compare(unsigned char c) { lcd_ly_compare = c; }

void lcd_set_window_y(unsigned char n) { window_y = n; }

void lcd_set_window_x(unsigned char n) { window_x = n; }

static void swap(struct sprite *a, struct sprite *b) {
  struct sprite c;

  c = *a;
  *a = *b;
  *b = c;
}

static void sort_sprites(struct sprite *s, int n) {
  int swapped, i;

  do {
    swapped = 0;
    for (i = 0; i < n - 1; i++) {
      if (s[i].x < s[i + 1].x) {
        swap(&s[i], &s[i + 1]);
        swapped = 1;
      }
    }
  } while (swapped);
}

#define GAMEBOY_HEIGHT 144
#define GAMEBOY_WIDTH 160

static void draw_bg_and_window(uint8_t *frame_buffer, int line) {
  unsigned int map_select, map_offset, tile_num, tile_addr, xm, ym;
  unsigned char b1, b2, mask, colour;

  if (window_enabled && line >= window_y && (line - window_y) < 144) {
    xm = 0;
    ym = line - window_y;
    map_select = window_tilemap_select;
  } else {
    /* Convert LCD x,y into full 256*256 style internal coords */
    if (!bg_enabled) {
      for (int x = 0; x < GAMEBOY_WIDTH; ++x)
        frame_buffer[line * GAMEBOY_WIDTH + x] = 0;
      return;
    }
    xm = scroll_x % 256;
    ym = (line + scroll_y) % 256;
    map_select = tilemap_select;
  }

  // manualy unrolled loop. It contains 3 parts
  // - first loop draws partially visible tile on the left of the screen
  // - second loop draws fully visible tiles
  // - third loop draws partially visible tile on the right of the screen
  int x = 0;
  for (; xm % 8 != 0; ++x, xm = (x + scroll_x) % 256) {
    map_offset = (ym / 8) * 32 + xm / 8;

    tile_num = gbByte(0x9800 + map_select * 0x400 + map_offset);
    if (bg_tiledata_select)
      tile_addr = 0x8000 + tile_num * 16;
    else
      tile_addr = 0x9000 + ((signed char)tile_num) * 16;

    b1 = gbByte(tile_addr + (ym % 8) * 2);
    b2 = gbByte(tile_addr + (ym % 8) * 2 + 1);
    mask = 128 >> (xm % 8);
    colour = (!!(b2 & mask) << 1) | !!(b1 & mask);

    frame_buffer[line * GAMEBOY_WIDTH + x] = bgpalette[colour];
  }
  constexpr int tile_size = 8;
  for (; x <= GAMEBOY_WIDTH - tile_size;
       x += tile_size, xm = (xm + tile_size) % 256) {
    /* Which pixel is this tile on? Find its offset. */
    /* (y/8)*32 calculates the offset of the row the y coordinate is on.
     * As 256/32 is 8, divide by 8 to map one to the other, this is the row
     * number. Then multiply the row number by the width of a row, 32, to find
     * the offset. Finally, add x/(256/32) to find the offset within that row.
     */
    map_offset = (ym / tile_size) * 32 + xm / tile_size;

    tile_num = gbByte(0x9800 + map_select * 0x400 + map_offset);
    if (bg_tiledata_select)
      tile_addr = 0x8000 + tile_num * 16;
    else
      tile_addr = 0x9000 + ((signed char)tile_num) * 16;

    b1 = gbByte(tile_addr + (ym % tile_size) * 2);
    b2 = gbByte(tile_addr + (ym % tile_size) * 2 + 1);
    for (int tile_offset = 0; tile_offset < tile_size; ++tile_offset) {
      mask = 128 >> (tile_offset);
      colour = (!!(b2 & mask) << 1) | !!(b1 & mask);

      frame_buffer[line * GAMEBOY_WIDTH + x + tile_offset] = bgpalette[colour];
    }
  }
  if (x < GAMEBOY_WIDTH) {
    map_offset = (ym / tile_size) * 32 + xm / tile_size;

    tile_num = gbByte(0x9800 + map_select * 0x400 + map_offset);
    if (bg_tiledata_select)
      tile_addr = 0x8000 + tile_num * 16;
    else
      tile_addr = 0x9000 + ((signed char)tile_num) * 16;

    b1 = gbByte(tile_addr + (ym % tile_size) * 2);
    b2 = gbByte(tile_addr + (ym % tile_size) * 2 + 1);
    for (int tile_offset = 0; tile_offset < GAMEBOY_WIDTH - x; ++tile_offset) {
      mask = 128 >> (tile_offset);
      colour = (!!(b2 & mask) << 1) | !!(b1 & mask);

      frame_buffer[line * GAMEBOY_WIDTH + x + tile_offset] = bgpalette[colour];
    }
  }
}

static void draw_sprites(uint8_t *frame_buffer, int line, int nsprites,
                         struct sprite *s) {
  int i;

  for (i = 0; i < nsprites; i++) {
    unsigned int b1, b2, tile_addr, sprite_line, x;

    /* Sprite is offscreen */
    if (s[i].x < -7) continue;

    /* Which line of the sprite (0-7) are we rendering */
    sprite_line = s[i].flags & VFLIP ? (sprite_size ? 15 : 7) - (line - s[i].y)
                                     : line - s[i].y;

    /* Address of the tile data for this sprite line */
    tile_addr = 0x8000 + (s[i].tile * 16) + sprite_line * 2;

    /* The two bytes of data holding the palette entries */
    b1 = gbByte(tile_addr);
    b2 = gbByte(tile_addr + 1);

    /* For each pixel in the line, draw it */
    for (x = 0; x < 8; x++) {
      unsigned char mask, colour;
      byte *pal;

      if ((s[i].x + x) >= 160) continue;

      mask = s[i].flags & HFLIP ? 128 >> (7 - x) : 128 >> x;
      colour = ((!!(b2 & mask)) << 1) | !!(b1 & mask);
      if (colour == 0) continue;

      pal = (s[i].flags & PNUM) ? sprpalette2 : sprpalette1;
      /* Sprite is behind BG, only render over palette entry 0 */
      if (s[i].flags & PRIO) {
        unsigned int temp = frame_buffer[line * GAMEBOY_WIDTH + (x + s[i].x)];
        if (temp != pal[bgpalette[0]]) continue;
      }
      frame_buffer[line * GAMEBOY_WIDTH + x + s[i].x] = pal[colour];
    }
  }
}

static void render_line(int line) {
  int i, c = 0;

  struct sprite s[10];
  uint8_t *buffer = sdl_get_framebuffer();

  for (i = 0; i < 40; i++) {
    int y;

    y = gbByte(0xFE00 + (i * 4)) - 16;
    if (line < y || line >= y + 8 + (sprite_size * 8)) continue;

    s[c].y = y;
    s[c].x = gbByte(0xFE00 + (i * 4) + 1) - 8;
    s[c].tile = gbByte(0xFE00 + (i * 4) + 2);
    s[c].flags = gbByte(0xFE00 + (i * 4) + 3);
    c++;

    if (c == 10) break;
  }

  if (c) sort_sprites(s, c);

  /* Draw the background layer */
  draw_bg_and_window(buffer, line);

  draw_sprites(buffer, line, c, s);
}

#define CYCLES_PER_FRAME (70224 / 4)
#define CYCLES_PER_LINE (456 / 4)

bool lcd_cycle(unsigned int cycles) {
  static int this_frame_cycles = 0;
  static unsigned int prev_cycles = 0;
  static int sub_line = 0;
  static int prev_update_cycles = 0;
  if (!cycles) { this_frame_cycles = prev_cycles = sub_line = prev_update_cycles = lcd_line = 0; return false; }

  this_frame_cycles += cycles - prev_cycles;
  prev_cycles = cycles;
  if (this_frame_cycles >= CYCLES_PER_FRAME) {
    this_frame_cycles -= CYCLES_PER_FRAME;
    prev_update_cycles -= CYCLES_PER_FRAME;
  }

  if (this_frame_cycles < 456 / 4) {
    if (this_frame_cycles < 204 / 4)
      lcd_mode = 2;
    else if (this_frame_cycles < 284 / 4)
      lcd_mode = 3;
    else {
      lcd_mode = 0;
      lcd_line = 0;
    }
    return false;
  }

  sub_line += this_frame_cycles - prev_update_cycles;

  prev_update_cycles = this_frame_cycles;

  if (sub_line >= CYCLES_PER_LINE) {
    sub_line -= CYCLES_PER_LINE;

    if (lcd_line < 144) render_line(lcd_line);

    lcd_line += 1;

    if (lcd_line >= 144) lcd_mode = 1;

    if (ly_int && lcd_line == lcd_ly_compare) interrupt(INTR_LCDSTAT);

    if (lcd_line == 144) {
      interrupt(INTR_VBLANK);
      return true;
    }
  }
  return false;
}


// mbc


enum { NO_FILTER_WRITE, FILTER_WRITE };

static unsigned int bank_upper_bits;
static unsigned int ram_select;

/* Unfinished, no clock etc */
unsigned int MBC3_write_byte(unsigned short d, unsigned char i) {
  int bank;

  if (d < 0x2000) {
    return FILTER_WRITE;
  }

  if (d < 0x4000) {
    bank = i & 0x7F;

    if (bank == 0) bank++;

    mem_bank_switch(bank);

    return FILTER_WRITE;
  }

  if (d < 0x8000) return FILTER_WRITE;

  return NO_FILTER_WRITE;
}
unsigned int MBC1_write_byte(unsigned short d, unsigned char i) {
  int bank;

  if (d < 0x2000) {
    return FILTER_WRITE;
    /* TODO: Enable/disable SRAM */
  }

  /* Switch rom bank at 4000-7fff */
  if (d >= 0x2000 && d < 0x4000) {
    /* Bits 0-4 come from the value written to memory here,
     * bits 5-6 come from a seperate write to 4000-5fff if
     * RAM select is 1.
     */
    bank = i & 0x1F;
    if (!ram_select) bank |= bank_upper_bits;

    /* "Writing to this address space selects the lower 5 bits of the
     * ROM Bank Number (in range 01-1Fh). When 00h is written, the MBC
     * translates that to bank 01h also."
     * http://nocash.emubase.de/pandocs.htm#mbc1max2mbyteromandor32kbyteram
     */

    if (bank == 0 || bank == 0x20 || bank == 0x40 || bank == 0x60) bank++;

    mem_bank_switch(bank);

    return FILTER_WRITE;
  }

  /* Bit 5 and 6 of the bank selection */
  if (d >= 0x4000 && d < 0x6000) {
    bank_upper_bits = (i & 0x3) << 5;
    return FILTER_WRITE;
  }

  if (d >= 0x6000 && d <= 0x7FFF) {
    ram_select = i & 1;
    return FILTER_WRITE;
  }
  return NO_FILTER_WRITE;
}


// End Game Boy emulator source.
bool gbAlloc();
void gbFree();
static uint8_t *gbPixels, *gbShown;
static bool gbScreenValid;
static uint8_t gbKeys,gbDirs;
static uint32_t gbNext;
uint8_t *sdl_get_framebuffer(){return gbPixels;}
unsigned int sdl_get_buttons(){return gbKeys;}
unsigned int sdl_get_directions(){return gbDirs;}
unsigned int rom_get_mapper(){return NROM;}

static void gbStop(){if(gbCardOpen){aviBus();gbRomFile.close();closeCard();gbCardOpen=false;}gbFree();free(gbPixels);gbPixels=nullptr;free(gbShown);gbShown=nullptr;mediaRamEnd();}
static void gbControls();
static String gbStart(const String& path){
  mediaRamBegin();
  if(!mountCard()){closeCard();gbStop();return "Cannot mount SD card";}
  gbCardOpen=true;
  gbRomFile=SD.open(path.c_str(),FILE_READ);
  auto fail=[](const char* msg){SPI.end();touchBus();gbStop();return String(msg);};
  if(!gbRomFile || gbRomFile.isDirectory())return fail("Cannot open GB ROM");
  uint8_t h[0x150];
  if(gbRomFile.read(h,sizeof h)!=sizeof h)return fail("Cannot read GB header");
  uint8_t check=0;
  for(int i=0x134;i<=0x14c;i++)check-=h[i]+1;
  if(check!=h[0x14d])return fail("Invalid GB header checksum");
  if(h[0x143]==0xc0)return fail("Game Boy Color-only games are not supported");
  gbCartType=h[0x147];
  if(!(gbCartType<=3 || (gbCartType>=0x11 && gbCartType<=0x13)))
    return fail("Unsupported GB cartridge controller");
  if(h[0x148]>6 || (!gbCartType && h[0x148]))return fail("Unsupported GB ROM size");
  gbRomCount=2u<<h[0x148];
  if(gbRomFile.size()!=gbRomCount*16384u)return fail("GB ROM size does not match header");
  if(h[0x149]>2)return fail("GB cartridge needs more than 8 KiB RAM");
  gbRamBytes=h[0x149]==2?8192:h[0x149]==1?2048:0;
  if(!gbAlloc())return fail("Not enough RAM for GB banks");
  if(!gbRomFile.seek(0) || gbRomFile.read(gbBanks[0],16384)!=16384 ||
     gbRomFile.read(gbBanks[1],16384)!=16384)return fail("SD read failed while loading ROM");
  gbLoaded[0]=0;gbLoaded[1]=1;gbLow=1;gbHigh=gbMode=0;gbRamEnabled=gbReadError=false;
  if(!gbCartType){gbRomFile.close();closeCard();gbCardOpen=false;}
  else {SPI.end();touchBus();}
  gbPixels=(uint8_t*)calloc(160*144,1);
  if(!gbPixels){unsigned largest=ESP.getMaxAllocHeap()/1024;gbStop();return String("RAM: need 23 KiB frame; free ")+largest+" KiB";}
  gameboy_mem_init();
  cpu_init();timer_cycle(0);lcd_cycle(0);interrupt_disable();interrupt_set_IF(0);interrupt_set_mask(0);
  lcd_write_control(0x91);lcd_write_stat(0);lcd_write_scroll_x(0);lcd_write_scroll_y(0);lcd_set_window_x(0);lcd_set_window_y(0);lcd_set_ly_compare(0);lcd_write_bg_palette(0xfc);lcd_write_spr_palette1(0xff);lcd_write_spr_palette2(0xff);
  gbShown=(uint8_t*)malloc(160*144); // Optional cache; low memory falls back to full frames.
  gbScreenValid=false;
  gbKeys=gbDirs=0;gbNext=micros();
  lcd.fillScreen(0);gbControls();
  return String();
}
static void gbControls(){
  lcd.setTextSize(1);
  // Draw the arrows as shapes; the built-in font has no arrow glyphs.
  auto dpadArrow = [&](int cx, int cy, int dx, int dy) {
    lcd.fillTriangle(cx+dx*8, cy+dy*8,
                     cx-dx*4-dy*6, cy-dy*4+dx*6,
                     cx-dx*4+dy*6, cy-dy*4-dx*6, 0xffff);
  };
  lcd.fillRoundRect(40,190,38,98,5,0x235b);
  lcd.fillRoundRect(2,224,116,30,5,0x235b);
  dpadArrow(59,205,0,-1);
  dpadArrow(21,239,-1,0);
  dpadArrow(99,239,1,0);
  dpadArrow(59,273,0,1);
  button(130,224,44,30,"B",0x235b);button(184,224,52,30,"A",0x235b);
  button(124,258,54,30,"Select",0x235b);button(180,258,58,30,"Start",0x235b);
}
static void gbStep(bool down,int x,int y){
  auto hit=[&](int a,int b,int w){return down&&x>=a&&x<a+w&&y>=b&&y<b+30;};
  uint8_t dirs=hit(80,224,38)?1:hit(2,224,38)?2:hit(40,190,38)?4:hit(40,258,38)?8:0;
  uint8_t keys=hit(184,224,52)?1:hit(130,224,44)?2:hit(124,258,54)?4:hit(180,258,58)?8:0;
  if((dirs&~gbDirs)||(keys&~gbKeys))interrupt(INTR_JOYPAD);
  gbDirs=dirs;gbKeys=keys;
  if(gbReadError)return;
  uint32_t now=micros();if(int32_t(now-gbNext)<0)return;gbNext=now+16743;
  bool frame=false;uint32_t start=cpu_get_cycles();
  for(int i=0;i<18000 && cpu_get_cycles()-start<17556;i++){
    auto cycles=cpu_cycle();frame=lcd_cycle(cycles)||frame;timer_cycle(cycles);
  }
  if(gbReadError){lcd.fillRect(0,40,240,144,0);lcd.setCursor(12,90);lcd.setTextColor(0xffff,0);lcd.print("GB ROM read failed");return;}
  if(!frame)return;
  static const uint16_t colors[]={0x0841,0x43a4,0x8d88,0xded0};
  constexpr int band=160*8;
  uint16_t rows[band];
  bool writing=false, contiguous=false;
  for(int y=0;y<144;y+=8){
    const uint8_t* src=gbPixels+y*160;
    uint8_t* cached=gbShown?gbShown+y*160:nullptr;
    if(cached && gbScreenValid && memcmp(src,cached,band)==0){contiguous=false;continue;}
    if(!writing){lcd.startWrite();writing=true;}
    if(!contiguous)lcd.setAddrWindow(40,40+y,160,144-y);
    for(int i=0;i<band;i++)rows[i]=colors[src[i]&3];
    lcd.writePixels(rows,band);
    if(cached)memcpy(cached,src,band);
    contiguous=true;
  }
  if(writing)lcd.endWrite();
  gbScreenValid=true;
}


static uint8_t *nesRom;
static uint16_t nesColors[64];
static uint32_t nesNext, nesFrame;
static String nesPath;
static const char *nesMessage="";
void cyd_nes_line(const uint8_t *pixels,int y){
  if(y<8 || y>=232)return;
  if(y==8)lcd.setAddrWindow(8,24,224,224);
  uint16_t nesRow[224];
  for(int x=0;x<224;x++)nesRow[x]=nesColors[pixels[x*8/7]&63];
  lcd.writePixels(nesRow,224);
}
static void nesStop(){nes_shutdown();free(nesRom);nesRom=nullptr;mediaRamEnd();}
static String nesStart(const String &path){
  mediaRamBegin();
  if(!mountCard()){closeCard();mediaRamEnd();return "Cannot mount SD card";}
  File f=SD.open(path.c_str());uint8_t h[16];
  bool opened=f && !f.isDirectory();
  bool header=opened && f.read(h,16)==16 && !memcmp(h,"NES\x1a",4) && (h[7]&12)==0;
  int mapper=header?((h[7]&240)|(h[6]>>4)):-1;
  size_t n=header?16+size_t(h[4])*16384+size_t(h[5])*8192:0;
  String error;
  if(!opened)error="Cannot open NES ROM";
  else if(!header || (h[6]&4) || !h[4] || f.size()<n)error="Need a valid iNES ROM (no trainer)";
  else if(mapper>4)error="NES mapper not supported";
  else if((mapper==0 && (h[4]>2 || h[5]>1)) || (mapper==3 && (h[4]>2 || !h[5])) || (mapper==4 && h[4]<2))error="Invalid NES bank layout";
  else if(n>ESP.getMaxAllocHeap() || ESP.getFreeHeap()<n+36000 || !(nesRom=(uint8_t*)malloc(n)))error="Not enough RAM for this NES ROM";
  else if(!f.seek(0) || f.read(nesRom,n)!=n)error="Cannot read NES ROM";
  f.close();closeCard();
  if(error.length()){free(nesRom);nesRom=nullptr;mediaRamEnd();return error;}
  if(!nes_init(SYS_NES_NTSC,8000,false,nullptr)){free(nesRom);nesRom=nullptr;mediaRamEnd();return "Not enough RAM for NES core";}
  if(nes_insertcart(rom_loadmem(nesRom,n))<0){free(nesRom);nesRom=nullptr;mediaRamEnd();return "Cannot start NES ROM";}
  input_connect(0,NES_JOYPAD);
  for(int i=0;i<64;i++){auto c=nes_palettes[0]+i*3;nesColors[i]=lcd.color565(c[0],c[1],c[2]);}
  nesPath=path;nesNext=micros();nesFrame=0;nesMessage="";
  return "";
}
static void nesSave(bool save){
  int result=-1;
  if(mountCard()){
    String final=nesPath+".snss", temp=final+".tmp", backup=final+".bak";
    const String prefix="/sd";
    if(save){
      if(state_save((prefix+temp).c_str())==0){
        SD.remove(backup.c_str());
        bool had=SD.exists(final.c_str());
        if(!had || SD.rename(final.c_str(),backup.c_str())){
          if(SD.rename(temp.c_str(),final.c_str())){result=0;SD.remove(backup.c_str());}
          else if(had)SD.rename(backup.c_str(),final.c_str());
        }
      }
      SD.remove(temp.c_str());
    }else result=state_load((prefix+(SD.exists(final.c_str())?final:backup)).c_str());
  }
  closeCard();
  nesMessage=result==0?(save?"Saved to SD":"State loaded"):(save?"Could not save":"No valid save");
}
static void nesControls(){
  lcd.setTextSize(1);
  const char* labels[]={"Left","Up","Down","Right","B","A","Select","Start"};
  for(int i=0;i<8;i++)button((i%4)*60+2,250+(i/4)*27,56,25,labels[i],0x235b);
}
static void nesStep(bool down,int x,int y){
  static const uint8_t keys[]={NES_PAD_LEFT,NES_PAD_UP,NES_PAD_DOWN,NES_PAD_RIGHT,NES_PAD_B,NES_PAD_A,NES_PAD_SELECT,NES_PAD_START};
  input_update(0,down && y>=250 && y<304?keys[(y-250)/27*4+x/60]:0);
  uint32_t now=micros();if(int32_t(now-nesNext)<0)return;nesNext=now+16667;
  bool render=(nesFrame++%2)==0;
  if(render)lcd.startWrite();
  uint8_t line[NES_SCREEN_PITCH];
  nes_setvidbuf(line);nes_emulate(render);nes_setvidbuf(nullptr);
  if(render)lcd.endWrite();
}
void galaxyWallpaper(){
  uint16_t row[240];
  int16_t curve[240];
  for(int x=0;x<240;x++)curve[x]=x/3+int(18*sinf(x*.037f));
  lcd.startWrite();lcd.setAddrWindow(0,0,240,320);
  for(int y=0;y<320;y++){
    for(int x=0;x<240;x++){
      uint32_t h=uint32_t(x+241*y)*2654435761u;h^=h>>13;h*=2246822519u;
      int cloud=max(0,85-abs(y-275+curve[x]));
      int glow=cloud*(12+int((h>>26)&15))/25;
      row[x]=(h%487==0)?0xdfff:lcd.color565(4+glow,16+y/8+glow,37+y/7+glow);
    }
    lcd.writePixels(row,240);
  }
  lcd.endWrite();
  if(wallpaper.length())renderImage(wallpaper,17,303);
  lcd.fillRect(0,0,240,17,0x11CB);
  lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);lcd.setCursor(8,5);lcd.print("CYD   Brightness v");
  lcd.setCursor(188,5);lcd.print(WiFi.status()==WL_CONNECTED?"Wi-Fi":"Offline");
}

// --- tools_apps ---
static String note, noteStatus, calc="0";
static bool caps=false, symbolsNote=false, fresh=true;
static double leftValue=0;
static char op=0;
static const char* calcKeys[5]={"789/","456*","123-","0.=+","C"};
void toolsDraw(bool notes){
  center(notes?"Note":"Calc",120,22,1);
  lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);
  if(notes){
    lcd.setCursor(10,47);lcd.printf("%u/512 %s",unsigned(note.length()),noteStatus.c_str());
    for(unsigned i=note.length()>192?note.length()-192:0,j=0;i<note.length();i++,j++){
      lcd.setCursor(10+6*(j%36),66+11*(j/36));lcd.write(note[i]);
    }
    lightRows(symbolsNote,caps,137,31);
    lcd.fillRect(0,261,240,46,0xCE79);
    const char* labels[]={"Shift",symbolsNote?"ABC":"123/#","Space","Delete"};
    for(int i=0;i<4;i++)lightKey(i*60+2,262,56,19,labels[i],i==0?caps:i==1&&symbolsNote);
    lightKey(12,286,216,18,"Save",true);
  }else{
    lcd.setTextSize(2);lcd.setCursor(12,55);lcd.print(calc);
    lcd.setTextSize(1);if(op){lcd.setCursor(12,78);lcd.write(op);}
    for(int r=0;r<5;r++)for(int c=0;calcKeys[r][c];c++){
      char text[]={calcKeys[r][c],0};button(12+c*55,92+r*42,51,37,text,0x235B);
    }
  }
}
bool toolsTap(bool notes,int x,int y){
  if(notes){
    if(y>=137&&y<261){int r=(y-137)/31,c=keyColumn(symbolsNote,r,x);if(c<0||note.length()>=512)return false;
      char k=keys[symbolsNote][r][c];note+=char(caps?toupper(k):k);noteStatus="Unsaved";
    }else if(y>=262&&y<283){
      if(x<60)caps=!caps;else if(x<120)symbolsNote=!symbolsNote;
      else if(x<180){if(note.length()<512){note+=' ';noteStatus="Unsaved";}}
      else if(note.length()){note.remove(note.length()-1);noteStatus="Unsaved";}
    }else if(x>=12&&x<228&&y>=286&&y<307){prefs.putString("note",note);noteStatus=prefs.getString("note","\n")==note?"Saved":"Save failed";}
    else return false;
  }else{
    if(x<12||x>=232||y<92||y>=302||(x-12)%55>=51||(y-92)%42>=37)return false;
    int r=(y-92)/42,c=(x-12)/55;if(c>=int(strlen(calcKeys[r])))return false;
    char k=calcKeys[r][c];
    if(k=='C'){calc="0";op=0;fresh=true;}
    else if(isdigit(k)||k=='.'){
      if(fresh){calc="0";fresh=false;}
      if(k=='.'){if(calc.indexOf('.')<0)calc+='.';}
      else if(calc.length()<16){if(calc=="0")calc="";calc+=k;}
    }else{
      if(calc=="Error")return false;
      double value=strtod(calc.c_str(),nullptr);
      if(op&&!fresh){
        if(op=='/'&&value==0){calc="Error";op=0;fresh=true;return true;}
        value=op=='+'?leftValue+value:op=='-'?leftValue-value:op=='*'?leftValue*value:leftValue/value;
        char buf[24];snprintf(buf,sizeof(buf),"%.10g",value);calc=buf;
      }
      if(!isfinite(value)){calc="Error";op=0;fresh=true;return true;}
      leftValue=value;op=k=='='?0:k;fresh=true;
    }
  }
  return true;
}


static uint8_t grid[9], turn=1, outcome=0;
static uint8_t targetCell=0, score=0;
static void smallGame(){
  center(page==23?"Tic-Tac-Toe":"Target Tap",120,22,1);
  lcd.setTextSize(1);
  if(page==23)center(outcome==3?"Draw":outcome==1?"X wins":outcome==2?"O wins":turn==1?"X to play":"O to play",120,54,1);
  else {lcd.setCursor(88,50);lcd.printf("Score: %u",unsigned(score));}
  for(int i=0;i<9;i++)button(24+i%3*64,76+i/3*56,60,52,page==23?(grid[i]==1?"X":grid[i]==2?"O":" "):(i==targetCell?"Tap":" "),page==24&&i==targetCell?0x04B2:0x235B);
  button(24,254,192,38,"Restart",0x3186);
}

// Original mini games, unlocked locally through the store.
static uint8_t brickMap[10][12], brickColor=1;
static constexpr uint16_t brickColors[]={0x1084,0x65c6,0x9aa5,0x8c71,0x351f};
static void brickCell(int c,int r){
  lcd.fillRect(12+18*c,48+18*r,17,17,brickColors[brickMap[r][c]]);
}
static int dashX=240,dashY=0,dashSpeed=0,dashScore=0;
static uint32_t dashTick=0;
static bool dashRun=false,dashLost=false;
static constexpr int dashLevels=5, dashPerLevel=5;
static int dashLevel(){return min(dashScore/dashPerLevel,dashLevels-1);}
static void miniDraw(){
  if(page==32){
    center("Block Builder",120,25,1);
    for(int r=0;r<10;r++)for(int c=0;c<12;c++)brickCell(c,r);
    for(int c=0;c<5;c++)button(5+47*c,239,43,32,c?"":"Erase",brickColors[c]);
    lcd.drawRect(5+47*brickColor,239,43,32,TFT_WHITE);
    center("Pick a block, then tap the grid",120,285,1);
  }else{
    center("Cube Dash",120,25,1);
    lcd.fillRect(0,72,240,157,0x1084);
    lcd.drawFastHLine(0,208,240,TFT_WHITE);
    lcd.fillRect(37,192-dashY,16,16,0x07ff);
    lcd.fillTriangle(dashX,207,dashX+16,207,dashX+8,190,0xf986);
    lcd.setCursor(8,218);lcd.setTextSize(1);lcd.printf("L%d/%d  %d/%d",dashLevel()+1,dashLevels,dashScore,dashLevels*dashPerLevel);
    if(!dashRun)center(dashLost?"Tap to retry":dashScore==dashLevels*dashPerLevel?"You win! Tap to replay":"Tap to start",120,130,1);
  }
}
static void dashStep(bool tap){
  if(tap){
    if(!dashRun){dashX=239;dashY=dashSpeed=dashScore=0;dashTick=millis();dashRun=true;dashLost=false;miniDraw();}
    else if(!dashY)dashSpeed=9;
  }
  if(!dashRun||millis()-dashTick<30)return;
  dashTick=millis();dashX-=4+dashLevel();
  if(dashY||dashSpeed){dashY=max(0,dashY+dashSpeed--);if(!dashY)dashSpeed=0;}
  if(dashX<53&&dashX+16>37&&dashY<18){dashRun=false;dashLost=true;}
  if(dashX < -16){
    ++dashScore;
    dashX=239-(dashScore%3)*12;
    if(dashScore==dashLevels*dashPerLevel)dashRun=false;
  }
  miniDraw();
}

struct AppTile {const char* name;const char* symbol;int page;};
static const AppTile apps[2][20]={
 {{"Calendar","31",27},{"Photos","*",4},{"Maps","+",30},{"Videos",">",3},
  {"Notes","=",20},{"Clock","@",1},{"Wikipedia","W",18},{"Offline Help","?",28},
  {"App Store","A",31},{"Touch","+",6},{"Reset BG","R",29},{"Lock","L",8},{"App Maker","+",152},{"My REKEM","R",154}},
 {{"Platforms","P",9},{"3D Maze","M",10},{"Blocks","#",12},{"Snake","~",13},
  {"Quarry","Q",12},{"Cars","C",17},{"Game Ctr","#",15},{"Emulator","E",16}}
};
static const AppTile dock[]={{"Files","F",3},{"Photos","*",4},{"Safari","/",18},{"Settings","*",2}};
static int homeSheet=0,helpTopic=0;
static const AppTile storeApps[]={{"Calculator","=",21},{"TicTacToe","X",23},{"Target","+",24},{"Block Builder","#",32},{"Cube Dash",">",33},
 {"Weather","W",34},{"News","N",35},{"Stopwatch","S",36},{"Countdown","T",37},{"Dice","D",38},{"Coin Flip","C",39},{"Tap Count","#",40},{"Torch","*",41},{"Lights Out","L",42},{"Memory","M",43},{"Hi-Lo","?",44},{"Investor","$",45},{"Lessons","L",46},
{"Sum Sprint","S",74}};
static uint64_t installed[2]={};
static int storeBit(int i){return i==18?42:i;}
static bool hasApp(int i){int bit=storeBit(i);return installed[bit/64]&(1ULL<<(bit%64));}
static const char* const storeIdeas[]={
  "Flashcards","Packing List","Habit Tracker","Water Reminder","Focus Timer","Break Reminder","Sleep Log","Mood Diary","Shopping List","Chore Planner",
  "Book Log","Reading Timer","Recipe Cards","Pantry List","Meal Planner","Garden Log","Plant Watering","Pet Care Log","Bird Journal","Hiking Log",
  "Trip Checklist","Travel Diary","First Aid Guide","Camping Guide","Bike Checklist","Car Service Log","Home Inventory","Warranty Log","Gift Planner","Event Checklist",
  "Birthday List","Class Notes","Word Notebook","Spelling Drill","Morse Trainer","Flag Quiz","Capital Quiz","Country Cards","Space Facts","Moon Guide",
  "Cloud Guide","Tree Guide","Insect Guide","Ocean Facts","History Cards","Art Cards","Music Glossary","Chord Charts","Drum Pads","Beat Trainer",
  "Metronome","Sound Board","Pixel Painter","Sprite Editor","Color Palette","Doodle Pad","Stamp Maker","Pattern Maker","ASCII Art","Comic Cards",
  "Story Prompts","Poetry Prompts","Joke Cards","Riddle Deck","Adventure Log","Quest Journal","Monster Cards","Loot Picker","Name Picker","Team Picker",
  "Pong","Air Hockey","Brick Breaker","Pinball","Mini Golf","Table Curling","Penalty Shoot","Basket Shots","Archery","Darts",
  "Space Dodger","Asteroid Run","Moon Lander","Rocket Race","Tunnel Runner","Jetpack Run","Cave Flyer","Lava Jump","Ice Slide","River Crossing",
  "Frog Hopper","Train Switch","Pipe Connect","Mirror Maze","Laser Puzzle","Sokoban","Peg Solitaire","Sliding Tiles","Match Three","Color Flood",
  "Word Search","Hangman","Anagrams","Word Ladder","Letter Drop","Rhythm Tap","Simon Says","Whack a Mole","Firefly Catch","Bubble Pop",
  "Duck Pond","Fishing Game","Treasure Hunt","Dungeon Crawl","Island Escape","Zombie Dodge","Bug Defender","Tower Defense","Checkers","Reversi",
};
static constexpr int ideaCount=sizeof(storeIdeas)/sizeof(*storeIdeas);
static bool showIdeas=false;
static int storeSheet=0;
static const char* storeNotice="";
static bool storeTap=false;
static constexpr int storeCount=sizeof(storeApps)/sizeof(*storeApps);
static int visibleStoreCount(){return showIdeas?ideaCount:storeCount;}
static int homePages(){int count=0;for(int i=0;i<storeCount;i++)count+=hasApp(i);return 2+(count+19)/20;}
static const AppTile &homeApp(int i){
  static const AppTile empty{};
  if(homeSheet<2)return apps[homeSheet][i];
  i+=(homeSheet-2)*20;
  for(int j=0;j<storeCount;j++)if(hasApp(j)&&i--==0)return storeApps[j];
  return empty;
}


static String* localLines=nullptr;
static String ipCountry,ipCity,ipLat,ipLon;
static int localCount=0, headline=0;
static String localStatus;
static String jsonField(const String& text,const char* key){
 int i=text.indexOf(String('"')+key+'"'); if(i<0)return "";
 i=text.indexOf(':',i);if(i<0)return "";i++;
 while(i<int(text.length())&&isspace((unsigned char)text[i]))i++;
 bool quoted=text[i]=='"';if(quoted)i++;
 int end=i;
 while(end<int(text.length())&&(quoted?text[end]!='"':text[end]!=','&&text[end]!='}'&&!isspace((unsigned char)text[end])))end++;
 return text.substring(i,end);
}
// Selected public roots from Mozilla CA bundle (MPL 2.0), curl.se/docs/caextract.html.
static const char localRoots[] = R"CA(
-----BEGIN CERTIFICATE-----
MIIDXzCCAkegAwIBAgILBAAAAAABIVhTCKIwDQYJKoZIhvcNAQELBQAwTDEgMB4G
A1UECxMXR2xvYmFsU2lnbiBSb290IENBIC0gUjMxEzARBgNVBAoTCkdsb2JhbFNp
Z24xEzARBgNVBAMTCkdsb2JhbFNpZ24wHhcNMDkwMzE4MTAwMDAwWhcNMjkwMzE4
MTAwMDAwWjBMMSAwHgYDVQQLExdHbG9iYWxTaWduIFJvb3QgQ0EgLSBSMzETMBEG
A1UEChMKR2xvYmFsU2lnbjETMBEGA1UEAxMKR2xvYmFsU2lnbjCCASIwDQYJKoZI
hvcNAQEBBQADggEPADCCAQoCggEBAMwldpB5BngiFvXAg7aEyiie/QV2EcWtiHL8
RgJDx7KKnQRfJMsuS+FggkbhUqsMgUdwbN1k0ev1LKMPgj0MK66X17YUhhB5uzsT
gHeMCOFJ0mpiLx9e+pZo34knlTifBtc+ycsmWQ1z3rDI6SYOgxXG71uL0gRgykmm
KPZpO/bLyCiR5Z2KYVc3rHQU3HTgOu5yLy6c+9C7v/U9AOEGM+iCK65TpjoWc4zd
QQ4gOsC0p6Hpsk+QLjJg6VfLuQSSaGjlOCZgdbKfd/+RFO+uIEn8rUAVSNECMWEZ
XriX7613t2Saer9fwRPvm2L7DWzgVGkWqQPabumDk3F2xmmFghcCAwEAAaNCMEAw
DgYDVR0PAQH/BAQDAgEGMA8GA1UdEwEB/wQFMAMBAf8wHQYDVR0OBBYEFI/wS3+o
LkUkrk1Q+mOai97i3Ru8MA0GCSqGSIb3DQEBCwUAA4IBAQBLQNvAUKr+yAzv95ZU
RUm7lgAJQayzE4aGKAczymvmdLm6AC2upArT9fHxD4q/c2dKg8dEe3jgr25sbwMp
jjM5RcOO5LlXbKr8EpbsU8Yt5CRsuZRj+9xTaGdWPoO4zzUhw8lo/s7awlOqzJCK
6fBdRoyV3XpYKBovHd7NADdBj+1EbddTKJd+82cEHhXXipa0095MJ6RMG3NzdvQX
mcIfeg7jLQitChws/zyrVQ4PkX4268NXSb7hLi18YIvDQVETI53O9zJrlAGomecs
Mx86OyXShkDOOyyGeMlhLxS67ttVb9+E7gUJTb0o2HLO02JQZR7rkpeDMdmztcpH
WD9f
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICPzCCAcWgAwIBAgIQBVVWvPJepDU1w6QP1atFcjAKBggqhkjOPQQDAzBhMQsw
CQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3d3cu
ZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBHMzAe
Fw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVTMRUw
EwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5jb20x
IDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEczMHYwEAYHKoZIzj0CAQYF
K4EEACIDYgAE3afZu4q4C/sLfyHS8L6+c/MzXRq8NOrexpu80JX28MzQC7phW1FG
fp4tn+6OYwwX7Adw9c+ELkCDnOg/QW07rdOkFFk2eJ0DQ+4QE2xy3q6Ip6FrtUPO
Z9wj/wMco+I+o0IwQDAPBgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAd
BgNVHQ4EFgQUs9tIpPmhxdiuNkHMEWNpYim8S8YwCgYIKoZIzj0EAwMDaAAwZQIx
AK288mw/EkrRLTnDCgmXc/SINoyIJ7vmiI1Qhadj+Z4y3maTD/HMsQmP3Wyr+mt/
oAIwOWZbwmSNuJ5Q3KjVSaLtx9zRSX8XAbjIho9OjIgrqJqpisXRAL34VOKa5Vt8
sycX
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIF3jCCA8agAwIBAgIQAf1tMPyjylGoG7xkDjUDLTANBgkqhkiG9w0BAQwFADCB
iDELMAkGA1UEBhMCVVMxEzARBgNVBAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0pl
cnNleSBDaXR5MR4wHAYDVQQKExVUaGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNV
BAMTJVVTRVJUcnVzdCBSU0EgQ2VydGlmaWNhdGlvbiBBdXRob3JpdHkwHhcNMTAw
MjAxMDAwMDAwWhcNMzgwMTE4MjM1OTU5WjCBiDELMAkGA1UEBhMCVVMxEzARBgNV
BAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNleSBDaXR5MR4wHAYDVQQKExVU
aGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMTJVVTRVJUcnVzdCBSU0EgQ2Vy
dGlmaWNhdGlvbiBBdXRob3JpdHkwggIiMA0GCSqGSIb3DQEBAQUAA4ICDwAwggIK
AoICAQCAEmUXNg7D2wiz0KxXDXbtzSfTTK1Qg2HiqiBNCS1kCdzOiZ/MPans9s/B
3PHTsdZ7NygRK0faOca8Ohm0X6a9fZ2jY0K2dvKpOyuR+OJv0OwWIJAJPuLodMkY
tJHUYmTbf6MG8YgYapAiPLz+E/CHFHv25B+O1ORRxhFnRghRy4YUVD+8M/5+bJz/
Fp0YvVGONaanZshyZ9shZrHUm3gDwFA66Mzw3LyeTP6vBZY1H1dat//O+T23LLb2
VN3I5xI6Ta5MirdcmrS3ID3KfyI0rn47aGYBROcBTkZTmzNg95S+UzeQc0PzMsNT
79uq/nROacdrjGCT3sTHDN/hMq7MkztReJVni+49Vv4M0GkPGw/zJSZrM233bkf6
c0Plfg6lZrEpfDKEY1WJxA3Bk1QwGROs0303p+tdOmw1XNtB1xLaqUkL39iAigmT
Yo61Zs8liM2EuLE/pDkP2QKe6xJMlXzzawWpXhaDzLhn4ugTncxbgtNMs+1b/97l
c6wjOy0AvzVVdAlJ2ElYGn+SNuZRkg7zJn0cTRe8yexDJtC/QV9AqURE9JnnV4ee
UB9XVKg+/XRjL7FQZQnmWEIuQxpMtPAlR1n6BB6T1CZGSlCBst6+eLf8ZxXhyVeE
Hg9j1uliutZfVS7qXMYoCAQlObgOK6nyTJccBz8NUvXt7y+CDwIDAQABo0IwQDAd
BgNVHQ4EFgQUU3m/WqorSs9UgOHYm8Cd8rIDZsswDgYDVR0PAQH/BAQDAgEGMA8G
A1UdEwEB/wQFMAMBAf8wDQYJKoZIhvcNAQEMBQADggIBAFzUfA3P9wF9QZllDHPF
Up/L+M+ZBn8b2kMVn54CVVeWFPFSPCeHlCjtHzoBN6J2/FNQwISbxmtOuowhT6KO
VWKR82kV2LyI48SqC/3vqOlLVSoGIG1VeCkZ7l8wXEskEVX/JJpuXior7gtNn3/3
ATiUFJVDBwn7YKnuHKsSjKCaXqeYalltiz8I+8jRRa8YFWSQEg9zKC7F4iRO/Fjs
8PRF/iKz6y+O0tlFYQXBl2+odnKPi4w2r78NBc5xjeambx9spnFixdjQg3IM8WcR
iQycE0xyNN+81XHfqnHd4blsjDwSXWXavVcStkNr/+XeTWYRUc+ZruwXtuhxkYze
Sf7dNXGiFSeUHM9h4ya7b6NnJSFd5t0dCy5oGzuCr+yDZ4XUmFF0sbmZgIn/f3gZ
XHlKYC6SQK5MNyosycdiyA5d9zZbyuAlJQG03RoHnHcAP9Dc1ew91Pq7P8yF1m9/
qS3fuQL39ZeatTXaw2ewh0qpKJ4jjv9cJ2vhsE/zB+4ALtRZh8tSQZXq9EfX7mRB
VXyNWQKV3WKdwrnuWih0hKWbt5DHDAff9Yk2dDLWKMGwsAvgnEzDHNb842m1R0aB
L6KCq9NjRHDEjf8tM7qtj3u1cIiuPhnPQCjY/MiQu12ZIvVS5ljFH4gxQ+6IHdfG
jjxDah2nGN59PRbxYvnKkKj9
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICjzCCAhWgAwIBAgIQXIuZxVqUxdJxVt7NiYDMJjAKBggqhkjOPQQDAzCBiDEL
MAkGA1UEBhMCVVMxEzARBgNVBAgTCk5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNl
eSBDaXR5MR4wHAYDVQQKExVUaGUgVVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMT
JVVTRVJUcnVzdCBFQ0MgQ2VydGlmaWNhdGlvbiBBdXRob3JpdHkwHhcNMTAwMjAx
MDAwMDAwWhcNMzgwMTE4MjM1OTU5WjCBiDELMAkGA1UEBhMCVVMxEzARBgNVBAgT
Ck5ldyBKZXJzZXkxFDASBgNVBAcTC0plcnNleSBDaXR5MR4wHAYDVQQKExVUaGUg
VVNFUlRSVVNUIE5ldHdvcmsxLjAsBgNVBAMTJVVTRVJUcnVzdCBFQ0MgQ2VydGlm
aWNhdGlvbiBBdXRob3JpdHkwdjAQBgcqhkjOPQIBBgUrgQQAIgNiAAQarFRaqflo
I+d61SRvU8Za2EurxtW20eZzca7dnNYMYf3boIkDuAUU7FfO7l0/4iGzzvfUinng
o4N+LZfQYcTxmdwlkWOrfzCjtHDix6EznPO/LlxTsV+zfTJ/ijTjeXmjQjBAMB0G
A1UdDgQWBBQ64QmG1M8ZwpZ2dEl23OA1xmNjmjAOBgNVHQ8BAf8EBAMCAQYwDwYD
VR0TAQH/BAUwAwEB/zAKBggqhkjOPQQDAwNoADBlAjA2Z6EWCNzklwBBHU6+4WMB
zzuqQhFkoJ2UOQIReVx7Hfpkue4WQrO/isIJxOzksU0CMQDpKmFHjFJKS04YcPbW
RNZu9YO6bVi9JNlWSOrvxKJGgYhqOkbRqZtNyWHa0V1Xahg=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDQTCCAimgAwIBAgITBmyfz5m/jAo54vB4ikPmljZbyjANBgkqhkiG9w0BAQsF
ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6
b24gUm9vdCBDQSAxMB4XDTE1MDUyNjAwMDAwMFoXDTM4MDExNzAwMDAwMFowOTEL
MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv
b3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXj
ca9HgFB0fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM
9O6II8c+6zf1tRn4SWiw3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qw
IFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4utWp+UhnMJbulHheb4mjUcAwhmahRWa6
VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJGKLhD+rcdqsq08p8kDi1L
93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDEgEw+OyQm
jgSubJrIqg0CAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMC
AYYwHQYDVR0OBBYEFIQYzIU07LwMlJQuCFmcx7IQTgoIMA0GCSqGSIb3DQEBCwUA
A4IBAQCY8jdaQZChGsV2USggNiMOruYou6r4lK5IpDB/G/wkjUu0yKGX9rbxenDI
U5PMCCjjmCXPI6T53iHTfIUJrU6adTrCC2qJeHZERxhlbI1Bjjt/msv0tadQ1wUs
N+gDS63pYaACbvXy8MWy7Vu33PqUXHeeE6V/Uq2V8viTO96LXFvKWlJbYK8U90vv
o/ufQJVtMVT8QtPHRh8jrdkPSHCa2XV4cdFyQzR1bldZwgJcJmApzyMZFo6IQ6XU
5MsI+yMRQ+hDKXJioaldXgjUkK642M4UwtBV8ob2xJNDd2ZhwLnoQdeXeGADbkpy
rqXRfboQnoZsG4q5WTP468SQvvG5
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFQTCCAymgAwIBAgITBmyf0pY1hp8KD+WGePhbJruKNzANBgkqhkiG9w0BAQwF
ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6
b24gUm9vdCBDQSAyMB4XDTE1MDUyNjAwMDAwMFoXDTQwMDUyNjAwMDAwMFowOTEL
MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv
b3QgQ0EgMjCCAiIwDQYJKoZIhvcNAQEBBQADggIPADCCAgoCggIBAK2Wny2cSkxK
gXlRmeyKy2tgURO8TW0G/LAIjd0ZEGrHJgw12MBvIITplLGbhQPDW9tK6Mj4kHbZ
W0/jTOgGNk3Mmqw9DJArktQGGWCsN0R5hYGCrVo34A3MnaZMUnbqQ523BNFQ9lXg
1dKmSYXpN+nKfq5clU1Imj+uIFptiJXZNLhSGkOQsL9sBbm2eLfq0OQ6PBJTYv9K
8nu+NQWpEjTj82R0Yiw9AElaKP4yRLuH3WUnAnE72kr3H9rN9yFVkE8P7K6C4Z9r
2UXTu/Bfh+08LDmG2j/e7HJV63mjrdvdfLC6HM783k81ds8P+HgfajZRRidhW+me
z/CiVX18JYpvL7TFz4QuK/0NURBs+18bvBt+xa47mAExkv8LV/SasrlX6avvDXbR
8O70zoan4G7ptGmh32n2M8ZpLpcTnqWHsFcQgTfJU7O7f/aS0ZzQGPSSbtqDT6Zj
mUyl+17vIWR6IF9sZIUVyzfpYgwLKhbcAS4y2j5L9Z469hdAlO+ekQiG+r5jqFoz
7Mt0Q5X5bGlSNscpb/xVA1wf+5+9R+vnSUeVC06JIglJ4PVhHvG/LopyboBZ/1c6
+XUyo05f7O0oYtlNc/LMgRdg7c3r3NunysV+Ar3yVAhU/bQtCSwXVEqY0VThUWcI
0u1ufm8/0i2BWSlmy5A5lREedCf+3euvAgMBAAGjQjBAMA8GA1UdEwEB/wQFMAMB
Af8wDgYDVR0PAQH/BAQDAgGGMB0GA1UdDgQWBBSwDPBMMPQFWAJI/TPlUq9LhONm
UjANBgkqhkiG9w0BAQwFAAOCAgEAqqiAjw54o+Ci1M3m9Zh6O+oAA7CXDpO8Wqj2
LIxyh6mx/H9z/WNxeKWHWc8w4Q0QshNabYL1auaAn6AFC2jkR2vHat+2/XcycuUY
+gn0oJMsXdKMdYV2ZZAMA3m3MSNjrXiDCYZohMr/+c8mmpJ5581LxedhpxfL86kS
k5Nrp+gvU5LEYFiwzAJRGFuFjWJZY7attN6a+yb3ACfAXVU3dJnJUH/jWS5E4ywl
7uxMMne0nxrpS10gxdr9HIcWxkPo1LsmmkVwXqkLN1PiRnsn/eBG8om3zEK2yygm
btmlyTrIQRNg91CMFa6ybRoVGld45pIq2WWQgj9sAq+uEjonljYE1x2igGOpm/Hl
urR8FLBOybEfdF849lHqm/osohHUqS0nGkWxr7JOcQ3AWEbWaQbLU8uz/mtBzUF+
fUwPfHJ5elnNXkoOrJupmHN5fLT0zLm4BwyydFy4x2+IoZCn9Kr5v2c69BoVYh63
n749sSmvZ6ES8lgQGVMDMBu4Gon2nL2XA46jCfMdiyHxtN/kHNGfZQIG6lzWE7OE
76KlXIx3KadowGuuQNKotOrN8I1LOJwZmhsoVLiJkO/KdYE+HvJkJMcYr07/R54H
9jVlpNMKVv/1F2Rs76giJUmTtt8AF9pYfl3uxRuw0dFfIRDH+fO6AgonB8Xx1sfT
4PsJYGw=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIBtjCCAVugAwIBAgITBmyf1XSXNmY/Owua2eiedgPySjAKBggqhkjOPQQDAjA5
MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6b24g
Um9vdCBDQSAzMB4XDTE1MDUyNjAwMDAwMFoXDTQwMDUyNjAwMDAwMFowOTELMAkG
A1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJvb3Qg
Q0EgMzBZMBMGByqGSM49AgEGCCqGSM49AwEHA0IABCmXp8ZBf8ANm+gBG1bG8lKl
ui2yEujSLtf6ycXYqm0fc4E7O5hrOXwzpcVOho6AF2hiRVd9RFgdszflZwjrZt6j
QjBAMA8GA1UdEwEB/wQFMAMBAf8wDgYDVR0PAQH/BAQDAgGGMB0GA1UdDgQWBBSr
ttvXBp43rDCGB5Fwx5zEGbF4wDAKBggqhkjOPQQDAgNJADBGAiEA4IWSoxe3jfkr
BqWTrBqYaGFy+uGh0PsceGCmQ5nFuMQCIQCcAu/xlJyzlvnrxir4tiz+OpAUFteM
YyRIHN8wfdVoOw==
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIB8jCCAXigAwIBAgITBmyf18G7EEwpQ+Vxe3ssyBrBDjAKBggqhkjOPQQDAzA5
MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6b24g
Um9vdCBDQSA0MB4XDTE1MDUyNjAwMDAwMFoXDTQwMDUyNjAwMDAwMFowOTELMAkG
A1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJvb3Qg
Q0EgNDB2MBAGByqGSM49AgEGBSuBBAAiA2IABNKrijdPo1MN/sGKe0uoe0ZLY7Bi
9i0b2whxIdIA6GO9mif78DluXeo9pcmBqqNbIJhFXRbb/egQbeOc4OO9X4Ri83Bk
M6DLJC9wuoihKqB1+IGuYgbEgds5bimwHvouXKNCMEAwDwYDVR0TAQH/BAUwAwEB
/zAOBgNVHQ8BAf8EBAMCAYYwHQYDVR0OBBYEFNPsxzplbszh2naaVvuc84ZtV+WB
MAoGCCqGSM49BAMDA2gAMGUCMDqLIfG9fhGt0O9Yli/W651+kI0rz2ZVwyzjKKlw
CkcO8DdZEv8tmZQoTipPNU0zWgIxAOp1AE47xDqUEpHJWEadIRNyp4iciuRMStuW
1KyLa2tJElMzrdfkviT8tQp21KW8EA==
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFgzCCA2ugAwIBAgIORea7A4Mzw4VlSOb/RVEwDQYJKoZIhvcNAQEMBQAwTDEg
MB4GA1UECxMXR2xvYmFsU2lnbiBSb290IENBIC0gUjYxEzARBgNVBAoTCkdsb2Jh
bFNpZ24xEzARBgNVBAMTCkdsb2JhbFNpZ24wHhcNMTQxMjEwMDAwMDAwWhcNMzQx
MjEwMDAwMDAwWjBMMSAwHgYDVQQLExdHbG9iYWxTaWduIFJvb3QgQ0EgLSBSNjET
MBEGA1UEChMKR2xvYmFsU2lnbjETMBEGA1UEAxMKR2xvYmFsU2lnbjCCAiIwDQYJ
KoZIhvcNAQEBBQADggIPADCCAgoCggIBAJUH6HPKZvnsFMp7PPcNCPG0RQssgrRI
xutbPK6DuEGSMxSkb3/pKszGsIhrxbaJ0cay/xTOURQh7ErdG1rG1ofuTToVBu1k
ZguSgMpE3nOUTvOniX9PeGMIyBJQbUJmL025eShNUhqKGoC3GYEOfsSKvGRMIRxD
aNc9PIrFsmbVkJq3MQbFvuJtMgamHvm566qjuL++gmNQ0PAYid/kD3n16qIfKtJw
LnvnvJO7bVPiSHyMEAc4/2ayd2F+4OqMPKq0pPbzlUoSB239jLKJz9CgYXfIWHSw
1CM69106yqLbnQneXUQtkPGBzVeS+n68UARjNN9rkxi+azayOeSsJDa38O+2HBNX
k7besvjihbdzorg1qkXy4J02oW9UivFyVm4uiMVRQkQVlO6jxTiWm05OWgtH8wY2
SXcwvHE35absIQh1/OZhFj931dmRl4QKbNQCTXTAFO39OfuD8l4UoQSwC+n+7o/h
bguyCLNhZglqsQY6ZZZZwPA1/cnaKI0aEYdwgQqomnUdnjqGBQCe24DWJfncBZ4n
WUx2OVvq+aWh2IMP0f/fMBH5hc8zSPXKbWQULHpYT9NLCEnFlWQaYw55PfWzjMpY
rZxCRXluDocZXFSxZba/jJvcE+kNb7gu3GduyYsRtYQUigAZcIN5kZeR1Bonvzce
MgfYFGM8KEyvAgMBAAGjYzBhMA4GA1UdDwEB/wQEAwIBBjAPBgNVHRMBAf8EBTAD
AQH/MB0GA1UdDgQWBBSubAWjkxPioufi1xzWx/B/yGdToDAfBgNVHSMEGDAWgBSu
bAWjkxPioufi1xzWx/B/yGdToDANBgkqhkiG9w0BAQwFAAOCAgEAgyXt6NH9lVLN
nsAEoJFp5lzQhN7craJP6Ed41mWYqVuoPId8AorRbrcWc+ZfwFSY1XS+wc3iEZGt
Ixg93eFyRJa0lV7Ae46ZeBZDE1ZXs6KzO7V33EByrKPrmzU+sQghoefEQzd5Mr61
55wsTLxDKZmOMNOsIeDjHfrYBzN2VAAiKrlNIC5waNrlU/yDXNOd8v9EDERm8tLj
vUYAGm0CuiVdjaExUd1URhxN25mW7xocBFymFe944Hn+Xds+qkxV/ZoVqW/hpvvf
cDDpw+5CRu3CkwWJ+n1jez/QcYF8AOiYrg54NMMl+68KnyBr3TsTjxKM4kEaSHpz
oHdpx7Zcf4LIHv5YGygrqGytXm3ABdJ7t+uA/iU3/gKbaKxCXcPu9czc8FB10jZp
nOZ7BN9uBmm23goJSFmH63sUYHpkqmlD75HHTOwY3WzvUy2MmeFe8nI+z1TIvWfs
pA9MRf/TuTAjB0yPEL+GltmZWrSZVxykzLsViVO6LAUP5MSeGbEYNNVMnbrt9x+v
JJUEeKgDu+6B5dpffItKoZB0JaezPkvILFa9x8jvOOJckvB595yEunQtYQEgfn7R
8k8HWV+LLUNS60YMlOH1Zkd5d9VUWx+tJDfLRVpOoERIyNiwmcUVhAn21klJwGW4
5hpxbqCo8YLoRT5s1gLXCmeDBVrJpBA=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFWjCCA0KgAwIBAgISEdK7udcjGJ5AXwqdLdDfJWfRMA0GCSqGSIb3DQEBDAUA
MEYxCzAJBgNVBAYTAkJFMRkwFwYDVQQKExBHbG9iYWxTaWduIG52LXNhMRwwGgYD
VQQDExNHbG9iYWxTaWduIFJvb3QgUjQ2MB4XDTE5MDMyMDAwMDAwMFoXDTQ2MDMy
MDAwMDAwMFowRjELMAkGA1UEBhMCQkUxGTAXBgNVBAoTEEdsb2JhbFNpZ24gbnYt
c2ExHDAaBgNVBAMTE0dsb2JhbFNpZ24gUm9vdCBSNDYwggIiMA0GCSqGSIb3DQEB
AQUAA4ICDwAwggIKAoICAQCsrHQy6LNl5brtQyYdpokNRbopiLKkHWPd08EsCVeJ
OaFV6Wc0dwxu5FUdUiXSE2te4R2pt32JMl8Nnp8semNgQB+msLZ4j5lUlghYruQG
vGIFAha/r6gjA7aUD7xubMLL1aa7DOn2wQL7Id5m3RerdELv8HQvJfTqa1VbkNud
316HCkD7rRlr+/fKYIje2sGP1q7Vf9Q8g+7XFkyDRTNrJ9CG0Bwta/OrffGFqfUo
0q3v84RLHIf8E6M6cqJaESvWJ3En7YEtbWaBkoe0G1h6zD8K+kZPTXhc+CtI4wSE
y132tGqzZfxCnlEmIyDLPRT5ge1lFgBPGmSXZgjPjHvjK8Cd+RTyG/FWaha/LIWF
zXg4mutCagI0GIMXTpRW+LaCtfOW3T3zvn8gdz57GSNrLNRyc0NXfeD412lPFzYE
+cCQYDdF3uYM2HSNrpyibXRdQr4G9dlkbgIQrImwTDsHTUB+JMWKmIJ5jqSngiCN
I/onccnfxkF0oE32kRbcRoxfKWMxWXEM2G/CtjJ9++ZdU6Z+Ffy7dXxd7Pj2Fxzs
x2sZy/N78CsHpdlseVR2bJ0cpm4O6XkMqCNqo98bMDGfsVR7/mrLZqrcZdCinkqa
ByFrgY/bxFn63iLABJzjqls2k+g9vXqhnQt2sQvHnf3PmKgGwvgqo6GDoLclcqUC
4wIDAQABo0IwQDAOBgNVHQ8BAf8EBAMCAYYwDwYDVR0TAQH/BAUwAwEB/zAdBgNV
HQ4EFgQUA1yrc4GHqMywptWU4jaWSf8FmSwwDQYJKoZIhvcNAQEMBQADggIBAHx4
7PYCLLtbfpIrXTncvtgdokIzTfnvpCo7RGkerNlFo048p9gkUbJUHJNOxO97k4Vg
JuoJSOD1u8fpaNK7ajFxzHmuEajwmf3lH7wvqMxX63bEIaZHU1VNaL8FpO7XJqti
2kM3S+LGteWygxk6x9PbTZ4IevPuzz5i+6zoYMzRx6Fcg0XERczzF2sUyQQCPtIk
pnnpHs6i58FZFZ8d4kuaPp92CC1r2LpXFNqD6v6MVenQTqnMdzGxRBF6XLE+0xRF
FRhiJBPSy03OXIPBNvIQtQ6IbbjhVp+J3pZmOUdkLG5NrmJ7v2B0GbhWrJKsFjLt
rWhV/pi60zTe9Mlhww6G9kuEYO4Ne7UyWHmRVSyBQ7N0H3qqJZ4d16GLuc1CLgSk
ZoNNiTW2bKg2SnkheCLQQrzRQDGQob4Ez8pn7fXwgNNgyYMqIgXQBztSvwyeqiv5
u+YfjyW6hY0XHgL+XVAEV8/+LbzvXMAaq7afJMbfc2hIkCwU9D9SGuTSyxTDYWnP
4vkYxboznxSjBF25cfe1lNj2M8FawTSLfJvdkzrnE6JwYZ+vj+vYxXX4M2bUdGc6
N3ec592kD3ZDZopD8p/7DEJ4Y9HiD2971KE9dJeFt0g5QdYg/NA6s/rob8SKunE3
vouXsXgxT7PntgMTzlSdriVZzH81Xwj3QEUxeCp6
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICCzCCAZGgAwIBAgISEdK7ujNu1LzmJGjFDYQdmOhDMAoGCCqGSM49BAMDMEYx
CzAJBgNVBAYTAkJFMRkwFwYDVQQKExBHbG9iYWxTaWduIG52LXNhMRwwGgYDVQQD
ExNHbG9iYWxTaWduIFJvb3QgRTQ2MB4XDTE5MDMyMDAwMDAwMFoXDTQ2MDMyMDAw
MDAwMFowRjELMAkGA1UEBhMCQkUxGTAXBgNVBAoTEEdsb2JhbFNpZ24gbnYtc2Ex
HDAaBgNVBAMTE0dsb2JhbFNpZ24gUm9vdCBFNDYwdjAQBgcqhkjOPQIBBgUrgQQA
IgNiAAScDrHPt+ieUnd1NPqlRqetMhkytAepJ8qUuwzSChDH2omwlwxwEwkBjtjq
R+q+soArzfwoDdusvKSGN+1wCAB16pMLey5SnCNoIwZD7JIvU4Tb+0cUB+hflGdd
yXqBPCCjQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1Ud
DgQWBBQxCpCPtsad0kRLgLWi5h+xEk8blTAKBggqhkjOPQQDAwNoADBlAjEA31SQ
7Zvvi5QCkxeCmb6zniz2C5GMn0oUsfZkvLtoURMMA/cVi4RguYv/Uo7njLwcAjA8
+RHUjE7AwWHCFUyqqx0LMV87HOIAl0Qx5v5zli/altP+CAezNIm8BZ/3Hobui3A=
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICGzCCAaGgAwIBAgIQQdKd0XLq7qeAwSxs6S+HUjAKBggqhkjOPQQDAzBPMQsw
CQYDVQQGEwJVUzEpMCcGA1UEChMgSW50ZXJuZXQgU2VjdXJpdHkgUmVzZWFyY2gg
R3JvdXAxFTATBgNVBAMTDElTUkcgUm9vdCBYMjAeFw0yMDA5MDQwMDAwMDBaFw00
MDA5MTcxNjAwMDBaME8xCzAJBgNVBAYTAlVTMSkwJwYDVQQKEyBJbnRlcm5ldCBT
ZWN1cml0eSBSZXNlYXJjaCBHcm91cDEVMBMGA1UEAxMMSVNSRyBSb290IFgyMHYw
EAYHKoZIzj0CAQYFK4EEACIDYgAEzZvVn4CDCuwJSvMWSj5cz3es3mcFDR0HttwW
+1qLFNvicWDEukWVEYmO6gbf9yoWHKS5xcUy4APgHoIYOIvXRdgKam7mAHf7AlF9
ItgKbppbd9/w+kHsOdx1ymgHDB/qo0IwQDAOBgNVHQ8BAf8EBAMCAQYwDwYDVR0T
AQH/BAUwAwEB/zAdBgNVHQ4EFgQUfEKWrt5LSDv6kviejM9ti6lyN5UwCgYIKoZI
zj0EAwMDaAAwZQIwe3lORlCEwkSHRhtFcP9Ymd70/aTSVaYgLXTWNLxBo1BfASdW
tL4ndQavEi51mI38AjEAi/V3bNTIZargCyzuFJ0nN6T5U6VR5CmD1/iQMVtCnwr1
/q4AaOeMSQ+2b1tbFfLn
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIFVzCCAz+gAwIBAgINAgPlk28xsBNJiGuiFzANBgkqhkiG9w0BAQwFADBHMQsw
CQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEU
MBIGA1UEAxMLR1RTIFJvb3QgUjEwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAw
MDAwWjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZp
Y2VzIExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjEwggIiMA0GCSqGSIb3DQEBAQUA
A4ICDwAwggIKAoICAQC2EQKLHuOhd5s73L+UPreVp0A8of2C+X0yBoJx9vaMf/vo
27xqLpeXo4xL+Sv2sfnOhB2x+cWX3u+58qPpvBKJXqeqUqv4IyfLpLGcY9vXmX7w
Cl7raKb0xlpHDU0QM+NOsROjyBhsS+z8CZDfnWQpJSMHobTSPS5g4M/SCYe7zUjw
TcLCeoiKu7rPWRnWr4+wB7CeMfGCwcDfLqZtbBkOtdh+JhpFAz2weaSUKK0Pfybl
qAj+lug8aJRT7oM6iCsVlgmy4HqMLnXWnOunVmSPlk9orj2XwoSPwLxAwAtcvfaH
szVsrBhQf4TgTM2S0yDpM7xSma8ytSmzJSq0SPly4cpk9+aCEI3oncKKiPo4Zor8
Y/kB+Xj9e1x3+naH+uzfsQ55lVe0vSbv1gHR6xYKu44LtcXFilWr06zqkUspzBmk
MiVOKvFlRNACzqrOSbTqn3yDsEB750Orp2yjj32JgfpMpf/VjsPOS+C12LOORc92
wO1AK/1TD7Cn1TsNsYqiA94xrcx36m97PtbfkSIS5r762DL8EGMUUXLeXdYWk70p
aDPvOmbsB4om3xPXV2V4J95eSRQAogB/mqghtqmxlbCluQ0WEdrHbEg8QOB+DVrN
VjzRlwW5y0vtOUucxD/SVRNuJLDWcfr0wbrM7Rv1/oFB2ACYPTrIrnqYNxgFlQID
AQABo0IwQDAOBgNVHQ8BAf8EBAMCAYYwDwYDVR0TAQH/BAUwAwEB/zAdBgNVHQ4E
FgQU5K8rJnEaK0gnhS9SZizv8IkTcT4wDQYJKoZIhvcNAQEMBQADggIBAJ+qQibb
C5u+/x6Wki4+omVKapi6Ist9wTrYggoGxval3sBOh2Z5ofmmWJyq+bXmYOfg6LEe
QkEzCzc9zolwFcq1JKjPa7XSQCGYzyI0zzvFIoTgxQ6KfF2I5DUkzps+GlQebtuy
h6f88/qBVRRiClmpIgUxPoLW7ttXNLwzldMXG+gnoot7TiYaelpkttGsN/H9oPM4
7HLwEXWdyzRSjeZ2axfG34arJ45JK3VmgRAhpuo+9K4l/3wV3s6MJT/KYnAK9y8J
ZgfIPxz88NtFMN9iiMG1D53Dn0reWVlHxYciNuaCp+0KueIHoI17eko8cdLiA6Ef
MgfdG+RCzgwARWGAtQsgWSl4vflVy2PFPEz0tv/bal8xa5meLMFrUKTX5hgUvYU/
Z6tGn6D/Qqc6f1zLXbBwHSs09dR2CQzreExZBfMzQsNhFRAbd03OIozUhfJFfbdT
6u9AWpQKXCBfTkBdYiJ23//OYb2MI3jSNwLgjt7RETeJ9r/tSQdirpLsQBqvFAnZ
0E6yove+7u7Y/9waLd64NnHi/Hm3lCXRSHNboTXns5lndcEZOitHTtNCjv0xyBZm
2tIMPNuzjsmhDYAPexZ3FL//2wmUspO8IFgV6dtxQ/PeEMMA3KgqlbbC1j+Qa3bb
bP6MvPJwNQzcmRk13NfIRmPVNnGuV/u3gm3c
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICCTCCAY6gAwIBAgINAgPluILrIPglJ209ZjAKBggqhkjOPQQDAzBHMQswCQYD
VQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIG
A1UEAxMLR1RTIFJvb3QgUjMwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAw
WjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2Vz
IExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjMwdjAQBgcqhkjOPQIBBgUrgQQAIgNi
AAQfTzOHMymKoYTey8chWEGJ6ladK0uFxh1MJ7x/JlFyb+Kf1qPKzEUURout736G
jOyxfi//qXGdGIRFBEFVbivqJn+7kAHjSxm65FSWRQmx1WyRRK2EE46ajA2ADDL2
4CejQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQW
BBTB8Sa6oC2uhYHP0/EqEr24Cmf9vDAKBggqhkjOPQQDAwNpADBmAjEA9uEglRR7
VKOQFhG/hMjqb2sXnh5GmCCbn9MN2azTL818+FsuVbu/3ZL3pAzcMeGiAjEA/Jdm
ZuVDFhOD3cffL74UOO0BzrEXGhF16b0DjyZ+hOXJYKaV11RZt+cRLInUue4X
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIICCTCCAY6gAwIBAgINAgPlwGjvYxqccpBQUjAKBggqhkjOPQQDAzBHMQswCQYD
VQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIG
A1UEAxMLR1RTIFJvb3QgUjQwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAw
WjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2Vz
IExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQwdjAQBgcqhkjOPQIBBgUrgQQAIgNi
AATzdHOnaItgrkO4NcWBMHtLSZ37wWHO5t5GvWvVYRg1rkDdc/eJkTBa6zzuhXyi
QHY7qca4R9gq55KRanPpsXI5nymfopjTX15YhmUPoYRlBtHci8nHc8iMai/lxKvR
HYqjQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQW
BBSATNbrdP9JNqPV2Py1PsVq8JQdjDAKBggqhkjOPQQDAwNpADBmAjEA6ED/g94D
9J+uHXqnLrmvT/aDHQ4thQEd0dlq7A/Cr8deVl5c1RxYIigL9zC2L7F8AjEA8GE8
p/SgguMh1YQdc4acLa/KNJvxn7kjNuK8YAOdgLOaVsjh4rsUecrNIdSUtUlD
-----END CERTIFICATE-----
-----BEGIN CERTIFICATE-----
MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh
MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3
d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH
MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT
MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j
b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG
9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI
2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx
1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ
q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz
tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ
vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP
BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV
5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY
1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4
NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG
Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91
8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe
pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl
MrY=
-----END CERTIFICATE-----
)CA";
static bool localFetch(const String& url,bool news,const char* service,String& out){
 WiFiClientSecure tls;tls.setCACert(localRoots);tls.setHandshakeTimeout(5);
 HTTPClient req;req.useHTTP10(true);req.setConnectTimeout(4000);req.setTimeout(4000);
 if(!req.begin(tls,url)){localStatus=String(service)+": setup failed";return false;}
 req.addHeader("Accept-Encoding","identity");int code=req.GET();
 if(code!=200){localStatus=String(service)+(code<0?": HTTPS ":": HTTP ")+String(code);req.end();return false;}
 auto* stream=req.getStreamPtr();int left=req.getSize();uint32_t started=millis();
 String item;unsigned seen=0;
 while(left!=0&&millis()-started<6500&&seen<36000){
  if(!stream->available()){if(!req.connected())break;delay(2);continue;}
  int c=stream->read();if(c<0)continue;if(left>0)--left;++seen;
  if(!news){if(out.length()>=3500)break;out+=char(c);continue;}
  item+=char(c);
  if(item.endsWith("</item>")){
   int b=item.indexOf("<item>"),t=b<0?-1:item.indexOf("<title>",b),e=t<0?-1:item.indexOf("</title>",t);
   if(e>t){String title=item.substring(t+7,e);title.replace("&amp;","&");title.replace("&quot;","\"");title.replace("&#39;","'");title.replace("&apos;","'");localLines[localCount++]=title.substring(0,180);}
   item="";if(localCount==7)break;
  }
  if(item.length()>3500)item.remove(0,1500);
 }
 req.end();return true;
}
static bool coordinate(const String& value,float limit){
 char* end;float n=strtof(value.c_str(),&end);return value.length()&&!*end&&isfinite(n)&&fabsf(n)<=limit;
}
static void loadLocal(){
 if(!localLines){localLines=new(std::nothrow) String[7];if(!localLines){localStatus="Not enough RAM";return;}}
 localCount=headline=0;localStatus="";
 if(WiFi.status()!=WL_CONNECTED){localStatus="Connect to Wi-Fi first";return;}
 if(time(nullptr)<1700000000){localStatus="Wait for the clock to sync";return;}
 String data; if(!localFetch("https://ipwho.is/?fields=success,country_code,city,latitude,longitude",false,"Location",data))return;
 ipCountry=jsonField(data,"country_code");ipCity=jsonField(data,"city");ipLat=jsonField(data,"latitude");ipLon=jsonField(data,"longitude");
 if(jsonField(data,"success")!="true"||ipCountry.length()!=2||ipCountry[0]<'A'||ipCountry[0]>'Z'||ipCountry[1]<'A'||ipCountry[1]>'Z'||!coordinate(ipLat,90)||!coordinate(ipLon,180)){localStatus="IP location unavailable";return;}
 data="";
 if(page==34){
  if(!localFetch("https://api.open-meteo.com/v1/forecast?latitude="+ipLat+"&longitude="+ipLon+"&current=temperature_2m,apparent_temperature,wind_speed_10m",false,"Weather",data))return;
  int start=data.indexOf("\"current\"");if(start<0){localStatus="No current weather returned";return;}
  data=data.substring(start);
  localLines[0]="Temperature: "+jsonField(data,"temperature_2m")+" C";
  localLines[1]="Feels like: "+jsonField(data,"apparent_temperature")+" C";
  localLines[2]="Wind: "+jsonField(data,"wind_speed_10m")+" km/h";localCount=3;
 }else{
  String lang="en";
  const char* editions[]={"PL:pl","DE:de","FR:fr","IT:it","ES:es","BR:pt-419","JP:ja","KR:ko","NL:nl","UA:uk","CZ:cs","SE:sv","NO:no","DK:da","FI:fi","TR:tr","ID:id","MX:es-419","AR:es-419","TW:zh-Hant"};
  for(auto entry:editions)if(ipCountry==String(entry).substring(0,2))lang=entry+3;
  if(!localFetch("https://news.google.com/rss?hl="+lang+"-"+ipCountry+"&gl="+ipCountry+"&ceid="+ipCountry+":"+lang,true,"News",data))return;
  if(!localCount)localStatus="No regional headlines returned";
 }
}
static uint32_t utilityStart=0,utilityTime=0;
static bool utilityRunning=false;
static int utilityValue=0,utilityMoves=0,utilityLast=-1;
static uint16_t lightGrid=0,memoryDone=0;
static uint8_t memoryCards[12];
static int memoryOther=-1;
static uint32_t memoryHide=0;
static const char* utilityNames[]={"Stopwatch","Countdown","Dice","Coin Flip","Tap Counter","Screen Torch","Lights Out","Memory Match","Higher or Lower"};
static void toggleLights(int i){lightGrid^=1u<<i;if(i%4)lightGrid^=1u<<(i-1);if(i%4<3)lightGrid^=1u<<(i+1);if(i>=4)lightGrid^=1u<<(i-4);if(i<12)lightGrid^=1u<<(i+4);}
static void resetUtility(){
 utilityRunning=false;utilityTime=page==37?60000:0;utilityValue=page==44?random(1,14):0;utilityMoves=0;utilityLast=memoryOther=-1;memoryDone=0;memoryHide=0;lightGrid=0;
 if(page==42){for(int i=0;i<9;i++)toggleLights(random(16));if(!lightGrid)toggleLights(5);}
 if(page==43){for(int i=0;i<12;i++)memoryCards[i]=i/2;for(int i=11;i>0;i--){int j=random(i+1);uint8_t a=memoryCards[i];memoryCards[i]=memoryCards[j];memoryCards[j]=a;}}
}
static void timerDisplay(){
 uint32_t elapsed=utilityRunning?millis()-utilityStart:0;
 if(page==37&&utilityRunning&&elapsed>=utilityTime){utilityRunning=false;utilityTime=0;elapsed=0;}
 uint32_t secs=page==36?(utilityTime+elapsed)/1000:(utilityTime-elapsed+999)/1000;
 char buf[32];snprintf(buf,sizeof(buf),"%02lu:%02lu%s",(unsigned long)(secs/60),(unsigned long)(secs%60),page==37&&!secs?"  Done":"");
 lcd.fillRect(16,95,208,24,0x0843);lcd.setTextColor(TFT_WHITE);lcd.setTextSize(1);center(buf,120,102,1);
}
static void extraDraw(){
 if(page<=35){
  center(page==34?"Weather":"Country News",120,30,1);
  if(localStatus.length())center(localStatus.substring(0,38).c_str(),120,92,1);
  else if(localCount){
   center((page==34?ipCity.substring(0,28)+", "+ipCountry:ipCountry+" - Google News").c_str(),120,56,1);
   if(page==34){for(int i=0;i<localCount;i++)center(localLines[i].c_str(),120,108+i*30,1);center("Source: Open-Meteo",120,210,1);}
   else {String title=localLines[headline];for(unsigned i=0;i<title.length();i+=34){lcd.setCursor(18,100+16*(i/34));lcd.print(title.substring(i,i+34));}center((String(headline+1)+" / "+localCount+"  Swipe left or right").c_str(),120,210,1);}
  }
  center("Approximate location by public IP",120,236,1);button(16,258,208,35,"Refresh",0x235b);return;
 }
 if(page==41){lcd.fillRect(0,18,240,288,TFT_WHITE);return;}
 center(utilityNames[page-36],120,30,1);
 if(page<=37){timerDisplay();button(12,145,104,35,utilityRunning?"Pause":"Start",0x235b);button(124,145,104,35,"Reset",0x235b);if(page==37){button(12,195,104,35,"- 1 min",0x235b);button(124,195,104,35,"+ 1 min",0x235b);}return;}
 if(page<=40){String text=page==39?(utilityValue==1?"Heads":utilityValue==2?"Tails":"Tap to flip"):String(utilityValue);center(text.c_str(),120,100,1);button(16,145,208,42,page==38?"Roll":page==39?"Flip":"Count +1",0x235b);if(page==40)button(16,208,208,35,"Reset",0x235b);return;}
 if(page==42||page==43){
  for(int i=0;i<(page==42?16:12);++i){char label[2]={0,0};bool lit=page==42?(lightGrid&(1u<<i)):((memoryDone&(1u<<i))||i==utilityLast||i==memoryOther);if(page==43&&lit)label[0]='A'+memoryCards[i];button(12+i%4*55,66+i/4*42,50,36,label,lit?0x04b2:0x235b);}
  center(page==42?(!lightGrid?"Solved!":"Turn all lights off"):memoryDone==4095?"All pairs found!":"Find the matching pairs",120,239,1);
  button(16,258,208,34,"New puzzle",0x235b);return;
 }
 center((String("Card: ")+utilityValue+"    Streak: "+utilityMoves).c_str(),120,99,1);
 if(utilityLast>=0)center(utilityLast==1?"Correct!":utilityLast==2?"Tie":"Wrong guess",120,126,1);
 button(12,157,104,38,"Lower",0x235b);button(124,157,104,38,"Higher",0x235b);
}
static void extraTap(int x,int y){
 if(page<36){if(y>=258&&y<293){localStatus="Loading...";localCount=0;return;}return;}
 if(page<=37){
  if(y>=145&&y<180){if(x>=120)resetUtility();else if(utilityRunning){uint32_t n=millis()-utilityStart;utilityTime=page==36?utilityTime+n:utilityTime-min(n,utilityTime);utilityRunning=false;}else if(page==36||utilityTime){utilityRunning=true;utilityStart=millis();}}
  if(page==37&&!utilityRunning&&y>=195&&y<230){if(x<120)utilityTime-=min(utilityTime,uint32_t(60000));else if(utilityTime<5940000u)utilityTime+=60000u;}return;
 }
 if(page<=40){if(y>=145&&y<187){if(page==38)utilityValue=random(1,7);else if(page==39)utilityValue=random(1,3);else if(utilityValue<999999)++utilityValue;}if(page==40&&y>=208&&y<243)utilityValue=0;return;}
 if(page==42||page==43){
  if(y>=258&&y<292){resetUtility();return;}
  if(x<12||x>=232||y<66||y>=66+(page==42?168:126)||(x-12)%55>=50||(y-66)%42>=36)return;
  int i=(x-12)/55+4*((y-66)/42);
  if(page==42){if(lightGrid)toggleLights(i);return;}
  if(memoryOther>=0||i==utilityLast||(memoryDone&(1u<<i)))return;
  if(utilityLast<0)utilityLast=i;
  else if(memoryCards[i]==memoryCards[utilityLast]){memoryDone|=(1u<<i)|(1u<<utilityLast);utilityLast=-1;}
  else {memoryOther=i;memoryHide=millis();}return;
 }
 if(page==44&&y>=157&&y<195){int next=random(1,14);utilityLast=next==utilityValue?2:((next>utilityValue)==(x>=120)?1:0);if(utilityLast==1)++utilityMoves;else if(!utilityLast)utilityMoves=0;utilityValue=next;}
}
static uint32_t lockTick;
static bool aod=false;
static void appIcon(const AppTile &app,int col,int y,int index){
 if(!app.name)return;
 int x=30+60*col;
 const bool dockIcon=y>=254;
 const uint16_t palette[]={0x36a5,TFT_WHITE,TFT_WHITE,0x8410,0x04bf,TFT_WHITE,0xae75,0x361d,TFT_WHITE,TFT_WHITE,0x18c3,TFT_WHITE,0x44bd,0xd19e,0x04df,0x2cc8,0x18c3,0x8410,0x04bf,0x3186};
 const uint16_t dockColors[]={0x36a5,0x04df,TFT_WHITE,0xf947};
 uint16_t bg=dockIcon?dockColors[index]:palette[index];
 if(app.page==152)bg=0x635e;
 if(app.page==154)bg=0x0474;
 lcd.fillRoundRect(x-18,y,36,33,8,bg);
 int cy=y+16;
 int icon=-1;
 if(dockIcon){const int glyphs[]={21,2,22,-1};icon=glyphs[index];}
 else switch(app.page){case 27:icon=1;break;case 4:icon=2;break;case 30:icon=6;break;case 1:icon=5;break;case 31:icon=14;break;case 20:icon=8;break;case 34:icon=4;break;}

 if(app.page==152)icon=24;
 if(app.page==154)icon=25;
 switch(icon){
 case 24: for(int i=0;i<3;++i){lcd.fillRoundRect(x-12+i*3,cy-11+i*8,19,7,3,i==0?0x07ff:i==1?0xffe0:TFT_WHITE);}break;
 case 25: for(int i=0;i<4;++i)lcd.fillRoundRect(x-11+i%2*12,cy-11+i/2*12,10,10,3,i==3?0xffe0:TFT_WHITE);break;
 case 0: lcd.fillEllipse(x,cy-1,11,8,TFT_WHITE);lcd.fillTriangle(x-8,cy+4,x-10,cy+10,x,cy+5,TFT_WHITE);break;
 case 1: lcd.setTextSize(1);lcd.setTextColor(0xf800);lcd.setCursor(x-9,y+4);lcd.print("DAY");lcd.setTextColor(0x0000);lcd.setTextSize(2);lcd.setCursor(x-12,y+14);lcd.print(30);break;
 case 2: case 11:{const uint16_t petal[]={0xf800,0xfd20,0xffe0,0x07e0,0x07ff,0x001f,0xf81f,0xf8b5};const int dx[]={0,6,9,6,0,-6,-9,-6},dy[]={-9,-6,0,6,9,6,0,-6};for(int i=0;i<8;i++)lcd.fillCircle(x+dx[i],cy+dy[i],icon==2?5:6,petal[i]);break;}
 case 3: lcd.fillRoundRect(x-13,cy-8,26,17,3,0x0000);lcd.fillRect(x-8,cy-11,9,4,0x0000);lcd.drawCircle(x,cy,6,0xc618);lcd.fillCircle(x,cy,4,0x326e);break;
 case 4: lcd.fillCircle(x-5,cy-4,7,0xffe0);lcd.fillCircle(x+3,cy+1,7,TFT_WHITE);lcd.fillRoundRect(x-10,cy,23,8,4,TFT_WHITE);break;
 case 5: case 16:{bool clock=icon==5;uint16_t ink=clock?0x0000:TFT_WHITE;lcd.drawCircle(x,cy,13,ink);for(int i=0;i<12;i++){float ang=i*0.523599f;lcd.drawPixel(x+int(11*cosf(ang)),cy+int(11*sinf(ang)),ink);}lcd.drawLine(x,cy,x-5,cy-5,ink);lcd.drawLine(x,cy,x+7,cy-6,0xf800);break;}
 case 6: lcd.fillRect(x-14,cy-4,28,6,0xffdc);lcd.fillRect(x+5,cy-13,5,26,0xffdc);lcd.drawLine(x-13,cy+10,x+12,cy-10,0x001f);lcd.fillCircle(x-3,cy+1,7,0x04df);lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);lcd.setCursor(x-6,cy-2);lcd.print("M");break;
 case 7: lcd.fillRect(x-16,y+4,32,8,0x0000);for(int i=-14;i<13;i+=9)lcd.fillTriangle(x+i,y+11,x+i+5,y+4,x+i+9,y+4,TFT_WHITE);break;
 case 8: case 9: if(icon==8)lcd.fillRoundRect(x-17,y+1,34,9,4,0xffe0);for(int i=0;i<4;i++){lcd.drawFastHLine(x-9,cy-3+i*4,22,0xc618);if(icon==9)lcd.fillCircle(x-13,cy-3+i*4,1,palette[i*2]);}break;
 case 10: for(int i=0;i<5;i++)lcd.drawFastVLine(x-12+i*6,y+4,25,0x4208);lcd.drawLine(x-13,cy+6,x-4,cy-5,TFT_WHITE);lcd.drawLine(x-4,cy-5,x+3,cy+2,TFT_WHITE);lcd.drawLine(x+3,cy+2,x+13,cy-8,TFT_WHITE);break;
 case 12: case 15: for(int i=0;i<3;i++)lcd.fillRoundRect(x-12,cy-10+i*7,24,10,3,i==0?TFT_WHITE:i==1?0x07ff:0xfd20);break;
 case 13: case 23: lcd.fillCircle(x-5,cy+8,4,TFT_WHITE);lcd.drawFastVLine(x-2,cy-10,18,TFT_WHITE);lcd.fillRect(x-2,cy-10,10,4,TFT_WHITE);break;
 case 14: lcd.drawCircle(x,cy,12,TFT_WHITE);lcd.drawLine(x-7,cy+7,x+3,cy-8,TFT_WHITE);lcd.drawLine(x+7,cy+7,x-2,cy-8,TFT_WHITE);lcd.drawFastHLine(x-9,cy+3,18,TFT_WHITE);break;
 case 17: for(int i=5;i<14;i+=4)lcd.drawCircle(x,cy,i,TFT_WHITE);break;
 case 20: lcd.drawLine(x-9,cy-8,x+8,cy+8,TFT_WHITE);lcd.fillCircle(x-8,cy-7,5,TFT_WHITE);lcd.fillCircle(x+7,cy+7,5,TFT_WHITE);break;
 case 21: lcd.fillRect(x-12,cy-8,24,16,TFT_WHITE);lcd.drawLine(x-12,cy-8,x,cy+1,bg);lcd.drawLine(x+11,cy-8,x,cy+1,bg);break;
 case 22: lcd.fillCircle(x,cy,13,0x04df);lcd.fillTriangle(x+8,cy-9,x-3,cy-2,x+3,cy+2,0xf800);lcd.fillTriangle(x-8,cy+9,x-3,cy-2,x+3,cy+2,TFT_WHITE);break;
 default: lcd.setTextColor(bg==TFT_WHITE?0x0000:TFT_WHITE);lcd.setTextSize(2);lcd.setCursor(x-int(6*strlen(app.symbol)),y+9);lcd.print(app.symbol);break;
 }
 lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x0843);char label[10];snprintf(label,sizeof(label),"%.9s",app.name);
 lcd.fillRoundRect(x-29,y+33,58,10,2,0x0843);lcd.setCursor(x-3*int(strlen(label)),y+34);lcd.print(label);
}
static int investField=0, lessonDay=0, lessonSlot=0;
static String *invest=nullptr;
static String appNotice;
static const char* weekdays[]={"Monday","Tuesday","Wednesday","Thursday","Friday"};
static String lessonKey(int slot){return "lesson"+String(lessonDay*6+slot);}
static void newAppsDraw(){
 if(page==45){
   if(!invest)invest=new String[4]{"1000","100","5","10"};
   center("Investor",120,25,1);
   const char* labels[]={"Start","Monthly","Rate %","Years"};
   for(int i=0;i<4;i++)button((i%2)*120+3,43+(i/2)*25,114,23,(String(labels[i])+": "+invest[i]).c_str(),i==investField?0x04b2:0x235b);
   double base=invest[0].toDouble(), monthly=invest[1].toDouble(), annual=invest[2].toDouble()/100;
   int months=12*invest[3].toInt();
   double rate=expm1(log1p(annual)/12), balance=base;
   for(int i=0;i<months;i++)balance=balance*(1+rate)+monthly;
   center(("Total: "+String(balance,2)).c_str(),120,101,1);
   center(("Gain: "+String(balance-base-monthly*months,2)).c_str(),120,114,1);
   for(int i=0;i<12;i++)button(8+75*(i%3),133+34*(i/3),70,30,String("123456789.0<"[i]).c_str(),0x235b);
   center("Estimate only; excludes tax and fees",120,281,1);
 }else if(page==46){
   center("School timetable",120,25,1);
   button(8,43,48,28,"<",0x235b);button(184,43,48,28,">",0x235b);
   center(weekdays[lessonDay],120,51,1);
   for(int i=0;i<6;i++)button(8,79+i*33,224,29,(String(i+1)+". "+prefs.getString(lessonKey(i).c_str(),"Tap to edit")).c_str(),0x235b);
   center(appNotice.c_str(),120,284,1);
 }else if(page==47)wifiKeyboard(true);
 else if(page==48){
   center("Device settings",120,30,1);
   button(12,62,216,38,"microSD information",0x235b);
   button(12,111,216,38,"Calibrate touch",0x235b);
   button(12,160,216,38,"Factory reset",0x7800);
   center(appNotice.c_str(),120,227,1);
 }else if(page==49){
   center("Reset this CYD?",120,48,1);
   center("Erases Wi-Fi, apps and settings",120,85,1);
   center("Also erases notes and lessons",120,102,1);
   center("microSD files are not erased",120,119,1);
   button(12,177,100,38,"Cancel",0x235b);
   button(128,177,100,38,"Erase & restart",0x7800);
   center(appNotice.c_str(),120,245,1);
 }
}
struct Unit {const char *from,*to;float scale,offset;};
static const Unit units[]={
{"km","mi",0.621371,0},
{"cm","in",0.393701,0},
{"m","ft",3.28084,0},
{"mm","in",0.0393701,0},
{"kg","lb",2.20462,0},
{"g","oz",0.035274,0},
{"C","F",1.8,32},
{"C","K",1,273.15},
{"km/h","mph",0.621371,0},
{"m/s","km/h",3.6,0},
{"kn","km/h",1.852,0},
{"L","US gal",0.264172,0},
{"mL","US fl oz",0.033814,0},
{"m2","ft2",10.7639,0},
{"ha","acre",2.47105,0},
{"bar","psi",14.5038,0},
{"hPa","inHg",0.02953,0},
{"kWh","MJ",3.6,0},
{"kcal","kJ",4.184,0},
{"kW","hp",1.34102,0},
{"deg","rad",0.01745329252,0},
{"h","min",60,0},
{"MiB","KiB",1024,0},
{"Mb/s","MB/s",0.125,0},
{"mi","km",1.609344,0},
{"yd","m",.9144,0},
{"nmi","km",1.852,0},
{"um","mm",.001,0},
{"nm","um",.001,0},
{"st","kg",6.350293,0},
{"t","kg",1000,0},
{"oz","g",28.34952,0},
{"cup","mL",236.5882,0},
{"tsp","mL",4.928922,0},
{"tbsp","mL",14.78676,0},
{"pt","L",.4731765,0},
{"qt","L",.9463529,0},
{"ft3","L",28.31685,0},
{"in3","mL",16.38706,0},
{"yd2","m2",.8361274,0},
{"mi2","km2",2.589988,0},
{"in2","cm2",6.4516,0},
{"atm","kPa",101.325,0},
{"mmHg","kPa",.1333224,0},
{"Pa","kPa",.001,0},
{"eV","aJ",.1602176634,0},
{"BTU","kJ",1.055056,0},
{"Wh","J",3600,0},
{"hp","W",745.6999,0},
{"kV","V",1000,0},
{"mA","A",.001,0},
{"Ah","C",3600,0},
{"MHz","Hz",1000000,0},
{"turn","deg",360,0},
{"grad","deg",.9,0},
{"arcmin","deg",.016666667,0},
{"wk","d",7,0},
{"d","h",24,0},
{"s","ms",1000,0},
{"GB","MB",1000,0},
{"GiB","MiB",1024,0},
{"bit","byte",.125,0},
{"MB/s","Mb/s",8,0},
{"km/L","US mpg",2.352146,0}};
static String miniInput;
static char quizPrompt[40];
static int quizAnswer,quizOptions[3],quizScore,quizRounds;
static bool quizPage(){return (page>=74&&page<82)||page>=122;}
static void quizNext(){
 int a=random(2,13),b=random(2,13),c=random(1,100);
 quizAnswer=0;
 if(page>=122&&page<=143){
  int n=2+(page-122)%11;
  if(page<133){snprintf(quizPrompt,sizeof(quizPrompt),"%d x %d",a,n);quizAnswer=a*n;}
  else {snprintf(quizPrompt,sizeof(quizPrompt),"%d / %d",a*n,n);quizAnswer=a;}
 } else switch(page){
 case 144:snprintf(quizPrompt,sizeof(quizPrompt),"Double %d",c);quizAnswer=2*c;break;
 case 145:snprintf(quizPrompt,sizeof(quizPrompt),"Triple %d",c);quizAnswer=3*c;break;
 case 146:snprintf(quizPrompt,sizeof(quizPrompt),"Half of %d",2*c);quizAnswer=c;break;
 case 147:snprintf(quizPrompt,sizeof(quizPrompt),"Next even after %d",c);quizAnswer=c+2-c%2;break;
 case 148:snprintf(quizPrompt,sizeof(quizPrompt),"Next odd after %d",c);quizAnswer=c+1+c%2;break;
 case 149:snprintf(quizPrompt,sizeof(quizPrompt),"%d cubed",a);quizAnswer=a*a*a;break;
 case 150:snprintf(quizPrompt,sizeof(quizPrompt),"? + %d = %d",b,a+b);quizAnswer=a;break;
 case 151:c+=10;snprintf(quizPrompt,sizeof(quizPrompt),"Sum of digits: %d",c);quizAnswer=c/100+c/10%10+c%10;break;
 case 74:snprintf(quizPrompt,sizeof(quizPrompt),"%d + %d",a,b);quizAnswer=a+b;break;
 case 75:snprintf(quizPrompt,sizeof(quizPrompt),"%d - %d",a+b,b);quizAnswer=a;break;
 case 76:snprintf(quizPrompt,sizeof(quizPrompt),"%d x %d",a,b);quizAnswer=a*b;break;
 case 77:snprintf(quizPrompt,sizeof(quizPrompt),"%d / %d",a*b,b);quizAnswer=a;break;
 case 78:snprintf(quizPrompt,sizeof(quizPrompt),"Remainder: %d / %d",c,b);quizAnswer=c%b;break;
 case 79:snprintf(quizPrompt,sizeof(quizPrompt),"%d squared",a);quizAnswer=a*a;break;
 case 80:snprintf(quizPrompt,sizeof(quizPrompt),"Is %d odd or even?",c);quizAnswer=c%2;break;
 case 81:snprintf(quizPrompt,sizeof(quizPrompt),"Which number is largest?");quizAnswer=c+4;break;
 }
 for(int i=0;i<3;i++)quizOptions[i]=quizAnswer+(i==0?0:i==1?-1:1);
 if(page==81)quizOptions[2]=quizAnswer-2;
 if(page==80){quizOptions[0]=0;quizOptions[1]=1;}
 else for(int i=2;i>0;--i){int j=random(i+1),v=quizOptions[i];quizOptions[i]=quizOptions[j];quizOptions[j]=v;}
}
static void catalogDraw(){
 center(storeApps[18].name,120,31,1);
 if(quizPage()){
  center((String("Score: ")+quizScore+" / 10").c_str(),120,56,1);
  if(quizRounds>=10){center("Round complete",120,96,1);button(16,134,208,38,"Play again",0x235b);return;}
  center(quizPrompt,120,91,1);
  for(int i=0;i<(page==80?2:3);i++)button(16,134+48*i,208,38,page==80?(quizOptions[i]?"Odd":"Even"):String(quizOptions[i]).c_str(),0x235b);
  return;
 }
 const Unit &u=units[page<74?page-50:page-58];
 center((String(miniInput.length()?miniInput:"0")+" "+u.from).c_str(),120,62,1);
 center((String(miniInput.toFloat()*u.scale+u.offset,4)+" "+u.to).c_str(),120,90,1);
 const char* keys="789C456-123.0";
 for(int i=0;i<13;i++){char label[]={keys[i],0};button(8+(i%4)*57,112+(i/4)*44,52,38,label,0x235b);}
}
static void catalogTap(int x,int y){
 if(quizPage()){
  if(x<16||x>=224||y<134||(y-134)%48>=38)return;
  int row=(y-134)/48;
  if(quizRounds>=10){if(row==0){quizScore=quizRounds=0;quizNext();}return;}
  if(row>=(page==80?2:3))return;
  quizScore+=quizOptions[row]==quizAnswer;if(++quizRounds<10)quizNext();return;
 }
 if(x<8||x>=236||y<112||y>=288||(x-8)%57>=52||(y-112)%44>=38)return;
 int i=(y-112)/44*4+(x-8)/57;if(i>=13)return;
 char k="789C456-123.0"[i];
 if(k=='C')miniInput="";
 else if(miniInput.length()<10&&(k!='-'||!miniInput.length())&&(k!='.'||miniInput.indexOf('.')<0))miniInput+=k;
}
// REKEM v2 adds a category byte. Legacy v1 projects load as applications.
static uint8_t rkDraft[12]={'R','E','K','E',2,0,0,1,2,0,0,0}, rkApp[12];
static uint8_t rkCell,rkColor,rkSlot=1;
static unsigned rkCount;
static bool rkInstalled;
static const char* rkKey(uint8_t category){return category ? "rekemGame" : "rekem1";}
static const char* rkCategory(const uint8_t* a){return a[11]?"Game":"Application";}
static const char* rkStatus="";
static const char* const rkBlocks[]={"Empty","Next cell","Next color","Count tap","Reset sprite","Random tile","Prev cell"};
static const uint16_t rkColors[]={0xf800,0x07e0,0x05ff,0xffe0,0xf81f,0xffff};
static bool rkValid(const uint8_t* a){
 if(memcmp(a,rkDraft,4)||(a[4]!=1&&a[4]!=2)||a[5]>=16||a[6]>=6||a[11]>1)return false;
 for(int i=7;i<11;++i)if(a[i]>6)return false;
 return true;
}
static void rkReset(const uint8_t* a){rkCell=a[5];rkColor=a[6];rkCount=0;}
static bool rkDecode(size_t n){
 if(n==11&&rkApp[4]==1){rkApp[4]=2;rkApp[11]=0;}
 else if(n!=12||rkApp[4]!=2)return false;
 return rkValid(rkApp);
}
static void rkDraw(){
 if(page==152){
  center("App Maker",120,24,2);
  button(8,43,224,24,rkCategory(rkDraft),rkDraft[11]?0x792c:0x0474);
  for(int j=0;j<16;++j)lcd.fillRoundRect(10+(j%4)*25,71+(j/4)*24,22,22,4,j==rkDraft[5]?rkColors[rkDraft[6]]:0x3186);
  button(122,72,108,35,"Color",rkColors[rkDraft[6]]==0xffff?0x3186:0x235b);
  button(122,114,108,35,(String("File ")+rkSlot).c_str(),0x235b);
  center("On sprite tap: blocks run 1 to 4",120,172,1);
  for(int j=0;j<4;++j)button(8+j%2*115,184+j/2*27,109,25,(String(j+1)+" "+rkBlocks[rkDraft[7+j]]).c_str(),0x235b);
  button(8,240,109,36,"Test",0x235b);button(123,240,109,36,"Save to SD",0x235b);
  center(rkStatus,120,287,1);
 }else if(page==155){
  center("REKEM Installer",120,38,2);center(rkStatus,120,96,1);
  if(rkValid(rkApp)){center(rkCategory(rkApp),120,119,2);button(20,142,200,44,"Install / Replace",0x235b);}
 }else if(page==154&&!rkInstalled){
  center("My REKEM",120,38,2);center("Choose an installed project",120,76,1);
  button(20,105,200,42,"Application",0x0474);
  button(20,161,200,42,"Game",0x792c);
  center(rkStatus,120,229,1);
  center("Install .rekem files from Files",120,252,1);
 }else{
  center(page==153?"Test run":"My REKEM",120,27,2);
  center((String(rkCategory(page==153?rkDraft:rkApp))+" | Count: "+rkCount).c_str(),120,54,1);
  for(int j=0;j<16;++j)lcd.fillRoundRect(20+j%4*50,72+j/4*50,46,46,6,j==rkCell?rkColors[rkColor]:0x2104);
  center("Tap the colored tile",120,284,1);
 }
}
static void rkTap(int x,int y){
 if(page==152){
  rkStatus="";
  if(x>=8&&x<232&&y>=43&&y<67)rkDraft[11]^=1;
  else if(x>=10&&x<110&&y>=71&&y<167)rkDraft[5]=(x-10)/25+4*((y-71)/24);
  else if(x>=122&&x<230&&y>=72&&y<107)rkDraft[6]=(rkDraft[6]+1)%6;
  else if(x>=122&&x<230&&y>=114&&y<149)rkSlot=rkSlot%9+1;
  else if(x>=8&&x<232&&y>=184&&y<238){int i=7+(x>=123)+2*((y-184)/27);rkDraft[i]=(rkDraft[i]+1)%7;}
  else if(y>=240&&y<276){
   if(x<120){rkReset(rkDraft);page=153;}
   else {
    rkStatus="Cannot write SD card";
    if(mountCard()){
     String path=String("/app")+rkSlot+".rekem";
     File f=SD.open(path.c_str(),FILE_WRITE);
     if(f){bool ok=f.write(rkDraft,sizeof(rkDraft))==sizeof(rkDraft);f.close();rkStatus=ok?"Saved to SD root":"Save failed";}
    }
    closeCard();
   }
  }
 }else if(page==154&&!rkInstalled&&x>=20&&x<220&&((y>=105&&y<147)||(y>=161&&y<203))){
  const char* key=rkKey(y>=161);
  size_t n=prefs.getBytesLength(key);
  rkInstalled=(n==11||n==12)&&prefs.getBytes(key,rkApp,n)==n&&rkDecode(n)&&rkApp[11]==(y>=161);
  if(rkInstalled)rkReset(rkApp);else rkStatus="No project in this category";
 }else if(page==155&&x>=20&&x<220&&y>=142&&y<186&&rkValid(rkApp)){
  if(prefs.putBytes(rkKey(rkApp[11]),rkApp,sizeof(rkApp))==sizeof(rkApp)){rkInstalled=true;rkReset(rkApp);page=154;}
  else rkStatus="Install failed";
 }else if((page==153||(page==154&&rkInstalled))&&x>=20&&x<220&&y>=72&&y<272){
  if((x-20)/50+4*((y-72)/50)!=rkCell)return;
  const uint8_t* a=page==153?rkDraft:rkApp;
  for(int i=7;i<11;++i)switch(a[i]){
   case 1:rkCell=(rkCell+1)%16;break;
   case 2:rkColor=(rkColor+1)%6;break;
   case 3:++rkCount;break;
   case 4:rkReset(a);break;
   case 5:rkCell=(rkCell+random(1,16))%16;break;
   case 6:rkCell=(rkCell+15)%16;break;
  }
 }else return;
 draw();
}
static void rkOpen(const String& path){
 rkApp[0]=0;
 rkStatus="Cannot read SD card";
 if(mountCard()){
  File f=SD.open(path.c_str());
  rkStatus="Invalid REKEM file";
  size_t n=f?f.size():0;
  if((n==11||n==12)&&f.read(rkApp,n)==n&&rkDecode(n))rkStatus="Ready to install";
  else rkApp[0]=0;
  f.close();
 }
 closeCard();previewFrom=page;page=155;draw();
}
static void drawContent(){
  if(page!=0 && page!=8)lcd.fillScreen(0x0843);
  lcd.setTextColor(TFT_WHITE,0x0843);
  lcd.setTextSize(2);
  if(page==8){galaxyWallpaper();lockTick=millis();aod=false;applyBrightness();lockedMinute=-1;lockClock();button(12,241,216,42,">  Swipe to unlock",0x3186);return;}
  if(page>=152&&page<=155){rkDraw();return;}
  if(page>=45&&page<=49){newAppsDraw();return;}
  if(page==30){
    center("Offline Maps",120,23,1);
    String error=renderImage("/maps/map.png",40,225);
    if(error.length()){
      lcd.fillRect(0,40,240,225,0x0843);
      error=renderImage("/maps/map.jpg",40,225);
    }
    if(error.length()){
      lcd.fillRect(0,40,240,225,0x0843);
      center("No readable map",120,87,1);
      center("Copy map.png or map.jpg",120,118,1);
      center("to the maps folder on microSD.",120,135,1);
    }
    button(16,268,208,31,"Reload map",0x235b);return;
  }
  if(page==27){lockedMinute=-1;lockClock();center("Calendar",120,36,1);return;}
  if(page==28){center("Offline assistant",120,31,1);lcd.setTextSize(1);
    const char* tips[]={"Choose a topic below.","Open Settings and tap Scan.","Use FAT32 and MJPEG AVI.","Use iNES or ROM-only GB."};
    center(tips[helpTopic],120,70,1);
    for(int i=0;i<3;i++)button(16,108+i*50,208,40,i==0?"Connect Wi-Fi":i==1?"Play SD videos":"Open games",0x235b);
    center("Built-in help, not a chatbot",120,276,1);return;}

  if(page>=50&&page<152){catalogDraw();return;}
  if(page==31){
    button(8,27,224,25,showIdeas?"Ideas > Apps":"Apps > Ideas",0x235b);
    center((String(showIdeas?"Ideas only  ":"Apps  ")+(storeSheet+1)+" / "+((visibleStoreCount()+4)/5)).c_str(),120,57,1);
    for(int i=storeSheet*5;i<min(visibleStoreCount(),storeSheet*5+5);i++)button(8,76+39*(i%5),224,34,showIdeas?storeIdeas[i]:(String(storeApps[i].name)+(hasApp(i)?" - Remove":" - Install")).c_str(),0x235b);
    button(8,274,60,27,"Prev",0x235b);button(172,274,60,27,"Next",0x235b);
    if (*storeNotice) center(storeNotice,120,283,1);
    return;
  }
  if(page>=34&&page<=44){extraDraw();return;}
  if(page==14){wifiKeyboard();return;}
  if(page==20||page==21){toolsDraw(page==20);return;}
  if(page==15){chessDraw();return;}
  if(page==18){browserDraw();return;}
  if(page==19){lcd.fillScreen(0);if(aviError&&!aviActive)aviMessage(aviError);return;}
  if(page==10){
    scene();lcd.setTextSize(1);stick(62,264);
    lcd.setCursor(10,211);lcd.print("Find the green gate");
    return;
  }
  if(page==17){center("Grant Teft Cars",120,22,1);carsFrame();stick(62,264);button(152,219,80,48,"Fire",0x235B);return;}
  if(page==32||page==33){miniDraw();return;}
  if(page==23||page==24){smallGame();return;}
  if(page==11){center("GAMES",120,22,1);lcd.setTextSize(1);
    const char* games[]={"Platforms","3D Maze","Chess","Blocks","Snake","Quarry","Grant Teft Cars","Tic-Tac-Toe","Target Tap"};
    for(int i=0;i<9;i++)button(16,44+i*28,208,25,games[i],0x235B);return;}
  if(page==5||page==12||page==13){
    center(page==5?"Chess":page==12?(quarry?"Quarry":"Blocks"):"Snake",120,22,1);lcd.setTextSize(1);
    if(page==5){lcd.setCursor(12,41);lcd.printf("Score: %d",hits);face();player(fx,fy);}
    if(page==12){for(int j=0;j<132;j++)if(blocks[j/12][j%12])tile(j,blockColor[blocks[j/12][j%12]]);lcd.drawRect(12+bx*18,39+by*15,17,14,TFT_WHITE);button(152,214,80,42,quarry?"Mine":"Build",0x235B);if(quarry){lcd.setCursor(153,268);lcd.printf("Gold: %d",ore); }}
    if(page==13){for(int j=0;j<length;j++)tile(snake[j],0x07e0);tile(food,0xf800);button(152,214,80,42,"Restart",0x235B);}
    stick(62,264);return;
  }
  if(page==9){
    for(const auto &l:ledges)lcd.fillRect(l.x,l.y,l.w,4,0x04B2);
    lcd.drawFastVLine(221,37,15,TFT_WHITE);lcd.fillTriangle(221,37,221,45,231,41,0xf800);
    hero();lcd.setTextSize(1);
    stick(62,264);lcd.setCursor(139,235);lcd.print("Up = jump");return;
  }
  if(page)center(page==1?"Stopwatch":page==2?"Wi-Fi":page==3?"SD Card":page==4?"Gallery":page==5?"Arcade":page==16?"Emulator":"Image",120,22,1);
  if(!page){
    galaxyWallpaper();
    for(int i=0;i<20;i++)appIcon(homeApp(i),i%4,21+i/4*42,i);
    center("<",24,239,1);center(">",216,239,1);
    for(int i=0;i<homePages();i++)lcd.fillCircle(120+(2*i-homePages()+1)*6,243,3,i==homeSheet?TFT_WHITE:0x7bef);
    lcd.fillRoundRect(3,251,234,52,10,0x326e);
    for(int i=0;i<4;i++)appIcon(dock[i],i,254,i);
  } else {

    if(page==3 || page==4 || page==16){
      lcd.setTextSize(1);
      for(int i=0;i<count;i++) button(12,48+i*27,216,24,(String(folders[i]?"[+] ":"")+files[i]).substring(0,30).c_str(),0x235B);
      if(!count){lcd.setCursor(14,80);lcd.print(status);}
      lcd.setCursor(14,208);lcd.print(cardInfo);
      lcd.setCursor(14,260);lcd.print(binInfo);
      if(page==16 && !binInfo.length()){lcd.setCursor(14,260);lcd.print("iNES or GB (ROM-only, MBC1, MBC3)");}
      if(directory!="/")button(12,283,100,24,"Up folder",0x3186);
      button(12,220,100,35,offset?"Prev":"Refresh",0x3186);
      if(more)button(126,220,102,35,"Next",0x3186);
      lcd.setTextSize(2);
    }
    if(page==5){lcd.setCursor(16,50);lcd.printf("Score: %d",hits);lcd.fillCircle(gx,gy,19,0xffe0);lcd.fillCircle(gx-6,gy-5,2,0);lcd.fillCircle(gx+6,gy-5,2,0);lcd.drawFastHLine(gx-5,gy+6,11,0);}
    if(page==1) button(16,175,208,60,running?"Reset":"Start",0x235B);
    if(page==2){lastScan=-99;lcd.setTextSize(1);button(16,195,100,48,"Scan",0x04B2);button(124,195,100,48,"Reconnect",0x235B);button(16,266,208,32,"Device settings",0x235b);}
  }
  shown=~0u; lastScan=-99;
}
static int toolsFrom=0;
static bool gameFromMenu=false;
static void navBar(){
  lcd.fillRect(0,307,240,13,0x2104);
  lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x2104);
  lcd.setCursor(7,310);lcd.print("Back >   Home ^");
  lcd.setCursor(185,310);lcd.print("Tools");
  lcd.drawFastVLine(159,307,13,0x7bef);
}
static void toolsPanel(){
  for(int y=0;y<307;y++)lcd.drawFastHLine(0,y,240,lcd.color565(75+y/4,65+y/5,90+y/3));
  lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE);lcd.setCursor(12,7);lcd.print("Control Center");
  brightnessPanel();
  lcd.setTextColor(TFT_WHITE);lcd.setCursor(12,130);
  lcd.print(WiFi.status()==WL_CONNECTED?"Wi-Fi connected":"Wi-Fi offline");
  lcd.setCursor(12,146);lcd.print(wifiFailure.substring(0,36));
  if(page==25){
    button(12,177,100,35,"Save state",0x235b);button(124,177,104,35,"Load state",0x235b);
    lcd.setTextColor(TFT_WHITE,bg);lcd.setCursor(12,221);lcd.print(nesMessage);
  }else if(page!=19&&page!=22&&page!=8)button(12,177,216,35,"Wi-Fi settings",0x235b);
  button(12,254,216,42,"Close panel",0x3186);
}
void draw(){
  if(quickPanel)toolsPanel();
  else if(page==25){lcd.fillScreen(0);nesControls();nesFrame=0;}
  else if(page==22){lcd.fillRect(0,0,240,190,0);gbScreenValid=false;}
  else drawContent();
  if(!quickPanel&&page!=6&&page!=8&&page!=19){
    lcd.fillRect(0,0,240,17,0x2104);lcd.setTextSize(1);lcd.setTextColor(TFT_WHITE,0x2104);
    lcd.setCursor(7,5);lcd.print("Tools");time_t t=time(nullptr);if(t>1700000000){struct tm tm;localtime_r(&t,&tm);char txt[8];strftime(txt,sizeof(txt),"%H:%M",&tm);lcd.setCursor(105,5);lcd.print(txt);}lcd.setCursor(161,5);lcd.print(page==25?"NES":page==22?"Game Boy":WiFi.status()==WL_CONNECTED?"Online":"Offline");
  }
  if(page!=8&&(page!=19||quickPanel))navBar();else if(page==19&&(aviOverlay||!aviActive))aviControls();
  if(!quickPanel&&page==7&&previewPath.length())preview(previewPath);
}
static void navigate(bool home){
  quickPanel=false;
  if(page==19)aviStop();if(page==22)gbStop();if(page==25)nesStop();
  stickHeld=false;password="";
  if(home){page=0;homeSheet=0;toolsFrom=0;}
  else if(page==7||page==19||page==22||page==25)page=previewFrom;
  else if(page==153)page=152;
  else if(page==155)page=previewFrom;
  else if(page==14||page==48)page=2;
  else if(page==49)page=48;
  else if(page==47)page=46;
  else if(page==18&&!webEditing){if(linkedPage){linkedPage=false;results=true;}else{results=false;webEditing=true;}}
  else if(gameFromMenu && (page==9||page==10||page==12||page==13||page==15||page==17||page==23||page==24))page=11;
  else if(page==2&&toolsFrom){page=toolsFrom;toolsFrom=0;}
  else page=0;
  draw();
}
// Startup artwork, redrawn to fit the portrait display.
void showBootLogo(){
  lcd.fillScreen(TFT_WHITE);
  constexpr int cx=120, cy=126, rx=64, ry=51;
  for(int dy=-ry;dy<=ry;++dy){
    int dx=int(rx*sqrtf(1.0f-float(dy*dy)/(ry*ry)));
    lcd.drawFastHLine(cx-dx,cy+dy,2*dx+1,0x0000);
    if(dx>1){
      lcd.drawFastHLine(cx-dx+1,cy+dy,2*dx-1,0xf800);
      if(dy<0)lcd.drawFastHLine(cx-dx+1,cy+dy,dx-1,0xffe0);
    }
  }
  lcd.drawFastVLine(cx,cy-ry,ry+1,0);
  lcd.drawFastHLine(cx-rx,cy,rx+1,0);
  lcd.setTextSize(3);
  lcd.setTextColor(0x0000);
  lcd.setCursor(21,192);
  lcd.print("freertnb32");
  lcd.setTextSize(1);
  applyBrightness();
  delay(1300);
}
void setup(){
  digitalWrite(21,LOW); pinMode(21,OUTPUT);
  screenBus.begin(14,-1,13,15); lcd.init(240,320,SPI_MODE3); lcd.invertDisplay(false); lcd.setRotation(0);
  pinMode(5,OUTPUT); digitalWrite(5,HIGH);
  touchBus(); touch.begin(); touch.setRotation(0);
  WiFi.persistent(false);
  WiFi.onEvent([](WiFiEvent_t event, WiFiEventInfo_t info) {
    wifiReason.store(info.wifi_sta_disconnected.reason);
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  chessReset();
  prefs.begin("touch",false); if(prefs.getBytesLength("store4")==sizeof(installed))prefs.getBytes("store4",installed,sizeof(installed)); else installed[0]=prefs.getULong64("store3",prefs.getUInt("store2",prefs.getUChar("store",0)&31)); if(prefs.getBytesLength("cal2")==sizeof(cal))prefs.getBytes("cal2",&cal,sizeof(cal));
  note=prefs.getString("note", "");

  wallpaper=prefs.getString("wallpaper", "");
  if(wifiPrefs.begin("wifi",false) && wifiPrefs.getBytesLength("network")==sizeof(savedWifi)){
    wifiPrefs.getBytes("network",&savedWifi,sizeof(savedWifi));
    savedWifi.name[32]=savedWifi.key[64]=0;
    if(savedWifi.name[0]){
      ssid=savedWifi.name;joinKey=savedWifi.key;
      WiFi.mode(WIFI_STA);wifiStarted=millis();wifiJoining=wifiPending=true;
    }
  }
  brightness=constrain(int(prefs.getUChar("brightness",100)),20,100);
  showBootLogo();
  if(abs(cal.ax-cal.bx)<700 || abs(cal.ay-cal.by)<700)cal={200,240,3900,3850};
  page=0; draw(); applyBrightness();
}
void loop(){
  static bool was=false, waitRelease=false;
  TS_Point p=touch.getPoint();
  // Confirm release so a momentary pressure drop cannot end a tap or swipe.
  static bool contact=false;
  static uint32_t lastContact=0;
  static int rawX=0,rawY=0;
  const uint32_t now=millis();
  if(p.z>=(contact?240:350)){
    contact=true;lastContact=now;rawX=p.x;rawY=p.y;
  }else if(now-lastContact>=28){contact=false;}
  const bool down=contact;
  p.x=rawX;p.y=rawY;
  // Recovery works even if the stored coordinates are wrong.
  static const uint32_t recoveryStart=now;
  static uint32_t recoveryHold=0;
  if(now-recoveryStart<8000 && page==0){
    if(!down)recoveryHold=0;
    else if(!recoveryHold)recoveryHold=now;
    else if(now-recoveryHold>=1800){
      page=6;stage=0;calibrate();waitRelease=true;return;
    }
  }
  if(waitRelease){if(down){delay(2);return;}waitRelease=false;was=false;}
  const int x=constrain(map(p.x,cal.ax,cal.bx,20,219),0,239);
  const int y=constrain(map(p.y,cal.ay,cal.by,20,299),0,319);
  if(page==8){
    static int swipeX=-1,swipeY=-1;
    if(down&&!was){
      if(aod){draw();swipeX=-1;}
      else {swipeX=x<120&&y>=225&&y<295?x:-1;swipeY=y;lockTick=millis();}
    }
    if(down&&swipeX>=0&&x-swipeX>=85&&abs(y-swipeY)<38){
      swipeX=-1;page=0;homeSheet=0;draw();waitRelease=true;return;
    }
    if(!down){swipeX=-1;if(!aod&&millis()-lockTick>=12000){
      aod=true;analogWrite(21,20);lcd.fillScreen(0);lockedMinute=-1;
    }}
    lockClock();was=down;delay(12);return;
  }
  static int sx=-1,sy=0,lx=0,ly=0;
  static uint32_t pressStarted=0;
  bool homeTap=false,miniTap=false,panelTap=false,navTap=false;storeTap=false;
  if(down&&!was){sx=lx=x;sy=ly=y;pressStarted=millis();}
  if(down&&p.z>=350){lx=x;ly=y;}
  // A press on the navigation bar belongs only to navigation.
  if(down&&sy>=307&&sx>=0){was=true;delay(8);return;}
  if(!down&&was&&sx>=0){
    int dx=lx-sx,dy=ly-sy;
    const bool tap=abs(dx)<24&&abs(dy)<24;
    // Resistive touch can jump as pressure falls. A short press still
    // selects its initial tile unless it matches the page-swipe gesture.
    const bool iconTap=tap || millis()-pressStarted<=220;
    // Only the labeled Tools button can open the panel. Keep swipe to close.
    if(quickPanel&&dy>=55&&dy>2*abs(dx)){
      quickPanel=false;
      if(aviActive)aviNext=micros();
      if(page==22){lcd.fillRect(0,0,240,307,0);gbControls();}
      draw();
    }else if(sy>=307){
      const bool goHome=sx<160&&dy<=-55&&-dy>2*abs(dx);
      const bool goBack=sx<160&&dx>=55&&dx>2*abs(dy);
      if(goHome||goBack){
        if(goBack&&quickPanel){
          quickPanel=false;
          if(aviActive)aviNext=micros();
          if(page==22){lcd.fillRect(0,0,240,307,0);gbControls();}
          draw();
        }else navigate(goHome);
        sx=-1;was=false;return;
      }
      if(sx>=160&&tap){navTap=true;lx=sx;ly=sy;}
    }else if(!quickPanel&&(page==31||page==35)&&sy>=17&&sy<307){
      if(abs(dx)>=45&&abs(dx)>abs(dy)){
        if(page==31){storeNotice="";storeSheet=constrain(storeSheet+(dx<0?1:-1),0,(visibleStoreCount()-1)/5);draw();}
        if(page==35&&localCount){headline=constrain(headline+(dx<0?1:-1),0,localCount-1);draw();}
      }else if(tap){storeTap=true;lx=sx;ly=sy;}
    }else if(!quickPanel&&page==0&&sy>=17&&sy<307&&millis()-pressStarted>220&&abs(dx)>=48&&abs(dx)>abs(dy)){
      int next=constrain(homeSheet+(dx<0?1:-1),0,homePages()-1);
      if(next!=homeSheet){homeSheet=next;draw();}
    }
    else if(!quickPanel&&page==0&&sy<307&&iconTap){
      homeTap=true;lx=sx;ly=sy;
    }
    else if(quickPanel&&tap){panelTap=true;lx=sx;ly=sy;}
    else if(!quickPanel&&page>=152&&page<=155&&iconTap){rkTap(sx,sy);}
    else if(!quickPanel&&page>=50&&page<152&&tap){miniTap=true;lx=sx;ly=sy;}
    sx=-1;
  }
  if(!quickPanel&&!down){
    if((page==34||page==35)&&localStatus=="Loading..."){loadLocal();draw();}
    if((page==36||page==37)&&utilityRunning){static uint32_t last=0;if(millis()-last>=250){last=millis();timerDisplay();}}
    if(page==43&&memoryOther>=0&&millis()-memoryHide>=850){memoryOther=utilityLast=-1;draw();}
  }
  if(storeTap&&page==31&&lx>=8&&lx<232&&ly>=27&&ly<52){showIdeas=!showIdeas;storeSheet=0;storeNotice="";draw();}
  if(storeTap&&page==31&&!showIdeas&&lx>=8&&lx<232&&ly>=76&&ly<271&&(ly-76)%39<34){
    int i=storeSheet*5+(ly-76)/39;
    if(i<storeCount){const int slot=storeBit(i);auto &word=installed[slot/64]; const uint64_t bit=1ULL<<(slot%64); word^=bit;
      if(prefs.putBytes("store4",installed,sizeof(installed))==sizeof(installed))storeNotice=hasApp(i)?"Installed":"Removed";
      else {word^=bit;storeNotice="Save failed";}draw();}
  }
  if(storeTap&&page==31&&ly>=274&&ly<301&&((lx>=8&&lx<68)||(lx>=172&&lx<232))){storeSheet=constrain(storeSheet+(lx<68?-1:1),0,(visibleStoreCount()-1)/5);storeNotice="";draw();}
  if(miniTap){catalogTap(lx,ly);draw();}
  if(storeTap&&page==35&&ly>=258&&ly<293){extraTap(lx,ly);draw();}
  if(page==19&&!quickPanel&&down&&!was){
    if(aviActive&&!aviOverlay){aviOverlay=true;aviOverlayUntil=millis()+3500;aviControls();was=true;return;}
    if(aviActive&&y<27&&x>=172){aviPaused=!aviPaused;aviNext=micros();aviOverlayUntil=millis()+3500;aviControls();was=true;return;}
  }
  if(navTap){
    const int x=lx,y=ly;
    if(y>=307&&x>=160&&page!=6){
      // Media pauses here; its shared SD bus remains mounted until playback resumes.
      if(!quickPanel&&page==22){lcd.fillRect(0,0,240,307,bg);}
      quickPanel=!quickPanel;
      if(!quickPanel&&aviActive)aviNext=micros();
      if(!quickPanel&&page==22){lcd.fillRect(0,0,240,307,0);gbControls();}
      draw();
    }
    was=false;return;
  }
  if(quickPanel){
    if(panelTap){
      const int x=lx,y=ly;
      if(y>=59&&y<101){brightness=constrain(brightness+(x<120?-10:10),20,100);applyBrightness();prefs.putUChar("brightness",brightness);toolsPanel();}
      else if(y>=177&&y<212&&page==25){nesSave(x<120);toolsPanel();}
      else if(y>=177&&y<212&&page!=16&&page!=19&&page!=22){toolsFrom=page;quickPanel=false;page=2;draw();}
      else if(y>=254&&y<296){quickPanel=false;if(page==22){lcd.fillRect(0,0,240,307,0);gbControls();}draw();}
    }
    was=down;delay(3);return;
  }
  if(page==25){nesStep(down,x,y);was=down;delay(1);return;}
  if(page==22){gbStep(down,x,y);was=down;delay(1);return;}
  if(page==33&&!quickPanel)dashStep(down&&!was&&y>=72&&y<290);
  if(down || homeTap || page==9 || page==10 || page==5 || page==12 || page==13 || page==17){
    if(page==10){
      mazeStep(down,!was,x,y);if(page==0)draw();
    }else if(page==17){carsStep(down,!was,x,y);
    }else if(page==9||page==5||page==12||page==13){
      arcade(down,!was,x,y);
    }else if(page==11&&!was&&x>=16&&x<224&&y>=44&&y<296&&(y-44)%28<25){
      const int games[]={9,10,15,12,13,12,17,23,24};int g=(y-44)/28;gameFromMenu=true;page=games[g];
      if(page==12){quarry=g==5;ore=0;for(auto& row:blocks)for(auto& cell:row)cell=quarry?random(1,5):0;}stickHeld=false;
      if(page==9){px=15;py=198;vy=0;grounded=true;won=false;}
      if(page==10){mx=my=1.5f;angle=0;escaped=false;}
      
      if(page==17){carX=120;carY=180;droneX=80;droneY=51;shotY=-1;carsScore=0;}
      if(page==13)resetSnake();draw();
    }else if(!was&&(page==23||page==24)){
      if(x>=24&&x<216&&y>=254&&y<292){memset(grid,0,sizeof(grid));turn=1;outcome=score=0;targetCell=random(9);draw();}
      else if(x>=24&&x<216&&y>=76&&y<244&&(x-24)%64<60&&(y-76)%56<52){
        int i=(y-76)/56*3+(x-24)/64;
        if(page==24&&i==targetCell){if(score<255)++score;targetCell=(i+random(1,9))%9;draw();}
        if(page==23&&!outcome&&!grid[i]){
          grid[i]=turn;
          const uint8_t lines[][3]={{0,1,2},{3,4,5},{6,7,8},{0,3,6},{1,4,7},{2,5,8},{0,4,8},{2,4,6}};
          for(auto &line:lines)if(grid[line[0]]==turn&&grid[line[1]]==turn&&grid[line[2]]==turn)outcome=turn;
          if(!outcome){bool full=true;for(auto cell:grid)if(!cell)full=false;if(full)outcome=3;}
          turn=3-turn;draw();
        }
      }
    }else if(!was && page==6){
      if(!stage){trial.ax=p.x;trial.ay=p.y;stage=1;calibrate();waitRelease=true;return;}
      else if(abs(p.x-trial.ax)>700 && abs(p.y-trial.ay)>700){trial.bx=p.x;trial.by=p.y;cal=trial;prefs.putBytes("cal2",&cal,sizeof(cal));page=0;homeSheet=0;draw();waitRelease=true;return;}
      else {stage=0;calibrate();}
    }else if((was&&!homeTap) || page==6){}
    else if(page==0){
      const int x=lx,y=ly;
      if(homeTap&&y>=231&&y<254&&(x<60||x>=180)){
        homeSheet=constrain(homeSheet+(x<60?-1:1),0,homePages()-1);draw();
      }else if(homeTap&&((y>=21&&y<231)||(y>=254&&y<301))){
        const AppTile &app=y>=254?dock[x/60]:homeApp(4*((y-21)/42)+x/60);
        if(app.name){
          gameFromMenu=false;toolsFrom=0;page=app.page;
          if(page==154){rkInstalled=false;rkStatus="";}
          if(page==31){showIdeas=false;storeSheet=0;storeNotice="";}
          if(page>=50&&page<152){miniInput="";quizScore=quizRounds=0;if(quizPage())quizNext();}
          if(page==34||page==35){localStatus="Loading...";localCount=0;}
          if(page>=36&&page<=44)resetUtility();
          if(page==33){dashRun=dashLost=false;dashY=dashScore=0;dashX=239;}
          if(page==29){wallpaper="";prefs.remove("wallpaper");page=0;}
          if(page==18){wikiSearch=y<254;searchMode=webEditing=true;results=linkedPage=false;webAddress="";webOffset=0;}
          if(page==3||page==4||page==16){directory="/";offset=0;listCard();}
          if(page==9){px=15;py=198;vy=0;grounded=true;won=false;}
          if(page==10){mx=my=1.5f;angle=0;escaped=false;}
          if(page==12){quarry=app.name[0]=='Q';ore=0;for(auto& row:blocks)for(auto& cell:row)cell=quarry?random(1,5):0;}
          if(page==13)resetSnake();
          if(page==6){stage=0;calibrate();}else draw();
          Serial.printf("App selected: %s (screen %d)\n",app.name,page);
        }
      }
    }
    else if(page==32){
      if(x>=12&&x<228&&y>=48&&y<228){int c=(x-12)/18,r=(y-48)/18;brickMap[r][c]=brickColor;brickCell(c,r);}
      else if(x>=5&&x<240&&y>=239&&y<271){brickColor=(x-5)/47;miniDraw();}
    }
    else if(page==34||(page>=36&&page<=44)){extraTap(x,y);draw();}
    else if(page==30&&y>=268&&y<299){draw();}
    else if(page==28&&y>=108&&y<248){helpTopic=1+(y-108)/50;draw();}
    else if(page==7 && previewOK && x>=12 && x<228 && y>=263 && y<295){wallpaper=previewPath;prefs.putString("wallpaper",wallpaper);page=0;draw();}
    else if(page==20||page==21){if(toolsTap(page==20,x,y))draw();}
    else if(page==18){browserTap(x,y);draw();}
    else if(page==15){chessTap(x,y);draw();}
    else if(page==45){
   if(!invest)invest=new String[4]{"1000","100","5","10"};
      if(y>=43&&y<91)investField=2*((y-43)/25)+x/120;
      else if(y>=133&&y<269&&x>=8&&x<228&&(x-8)%75<70&&(y-133)%34<30){
        char k="123456789.0<"[3*((y-133)/34)+(x-8)/75];
        String &v=invest[investField], next=v;
        if(k=='<'){if(next.length())next.remove(next.length()-1);}
        else if(next.length()<7&&(k!='.'||(investField!=3&&next.indexOf('.')<0)))next+=k;
        if(investField!=3||next.toInt()<=100)v=next;
      }draw();
    }
    else if(page==46){
      if(y>=43&&y<71){if(x<56)lessonDay=(lessonDay+4)%5;else if(x>=184)lessonDay=(lessonDay+1)%5;}
      else if(y>=79&&y<277&&(y-79)%33<29){lessonSlot=(y-79)/33;password=prefs.getString(lessonKey(lessonSlot).c_str(),"");upper=symbols=false;reveal=true;page=47;}
      draw();
    }
    else if(page==2&&y>=266&&y<298){appNotice="";page=48;draw();}
    else if(page==48){
      if(y>=62&&y<100){if(mountCard())appNotice=String("Card: ")+(unsigned long)(SD.cardSize()>>20)+" MiB";else appNotice="Cannot read FAT16/FAT32 card";closeCard();}
      else if(y>=111&&y<149){page=6;stage=0;calibrate();return;}
      else if(y>=160&&y<198){appNotice="";page=49;}
      draw();
    }
    else if(page==49&&y>=177&&y<215){
      if(x<120){page=48;appNotice="";}
      else if(wifiPrefs.clear()&&prefs.clear()){WiFi.disconnect(true,true);ESP.restart();}
      else appNotice="Reset incomplete; try again";
      draw();
    }
    else if(page==14||page==47){
      if(y>=88&&y<224){int r=(y-88)/34,c=keyColumn(symbols,r,x);if(c>=0&&password.length()<(page==47?24:64)){char k=keys[symbols][r][c];password+=upper?char(toupper(k)):k;}}
      else if(y>=225&&y<257){if(x<57)upper=!upper;else if(x<116)symbols=!symbols;else if(x<176){if(password.length()<(page==47?24:64))password+=' ';}else if(password.length())password.remove(password.length()-1);}
      else if(y>=263&&y<295){if(page==47){
        if(x>=115){prefs.putString(lessonKey(lessonSlot).c_str(),password);appNotice=prefs.getString(lessonKey(lessonSlot).c_str(),"\n")==password?"Saved":"Save failed";}
        if(x<100||x>=115){page=46;password="";}
      }else if(x<100)reveal=!reveal;else if(x>=115){
        WiFi.mode(WIFI_STA);
        WiFi.setAutoReconnect(false);
        WiFi.disconnect();
        wifiRetries=0;
        joinKey=password;wifiSave=true;
        wifiFailure=""; wifiStarted=millis(); wifiJoining=wifiPending=true;
        reveal=false;page=2;}}
      draw();
    }
    else if(page==2 && y>=58&&y<174 && !wifiJoining && wifiOffset+(y-58)/20<WiFi.scanComplete()){
      String chosen=WiFi.SSID(wifiOffset+(y-58)/20);if(chosen!=ssid||!password.length())password=chosen==savedWifi.name?savedWifi.key:"";ssid=chosen;upper=symbols=reveal=false;page=14;draw();
    }
    else if((page==3||page==4||page==16)&&y>=220&&y<255){if(x<115)offset=max(0,offset-6);else if(more)offset+=6;listCard();draw();}
    else if((page==3||page==4||page==16)&&directory!="/"&&x<112&&y>=283&&y<307){
      directory=directory.substring(0,directory.lastIndexOf('/')); if(!directory.length())directory="/";
      offset=0;listCard();draw();
    }
    else if((page==3||page==4||page==16)&&y>=48&&y<210&&(y-48)%27<24&&(y-48)/27<count){
      int i=(y-48)/27; String name=files[i];
      if(folders[i]){directory=sdPath(name);offset=0;listCard();draw();}
      else if(page==3&&name.substring(max(0,int(name.length())-6)).equalsIgnoreCase(".rekem")){rkOpen(sdPath(name));}
      else if(String(name).substring(max(0,int(name.length())-4)).equalsIgnoreCase(".avi")){previewFrom=page;page=19;lcd.fillScreen(0);aviStart(sdPath(name));}
      else if(name.substring(max(0,int(name.length())-4)).equalsIgnoreCase(".nes")){
        String error=nesStart(sdPath(name));
        if(error.length()){binInfo=error;draw();}else{previewFrom=page;page=25;draw();waitRelease=true;}
      }
      else if(String(name.substring(name.lastIndexOf('.'))).equalsIgnoreCase(".gb")||String(name.substring(name.lastIndexOf('.'))).equalsIgnoreCase(".gbc")){
        String error=gbStart(sdPath(name));
        if(error.length()){binInfo=error;draw();}else{previewFrom=page;page=22;draw();waitRelease=true;}
      }
      else if(name.substring(max(0,int(name.length())-4)).equalsIgnoreCase(".mp4")){binInfo="MP4 unsupported; use MJPEG AVI";draw();}
      else if(image(name)){previewFrom=page;page=7;previewPath=sdPath(name);draw();}
      else {
        String lower=name;lower.toLowerCase();binInfo="Cannot preview this file";
        if(mountCard()){
          File f=SD.open(sdPath(name).c_str());
          if(f){size_t bytes=f.size();int magic=f.read();
            binInfo=String((unsigned long)bytes)+" bytes";
            if(lower.endsWith(".bin")){
              binInfo+=magic==0xe9?" / ESP header?":" / BIN";
              binInfo+='\n';
              const char* hex="0123456789ABCDEF";
              for(int j=0;j<12 && magic>=0;j++,magic=f.read()){
                if(j)binInfo+=' ';
                binInfo+=hex[magic>>4];binInfo+=hex[magic&15];
              }
            }
          }else binInfo="Cannot read file";
          f.close();
        }else binInfo="Cannot read SD card";
        closeCard();draw();
      }
    }
    else if(page==1 && y>=175 && y<235){running=!running; started=millis(); draw();}
    else if(page==2 && y>=174 && y<193 && !wifiJoining && WiFi.scanComplete()>6){
      if(x<120)wifiOffset=max(0,wifiOffset-6);
      else if(wifiOffset+6<WiFi.scanComplete())wifiOffset+=6;
      lastScan=-99;
    }
    else if(page==2 && y>=195 && y<243 && WiFi.scanComplete()!=WIFI_SCAN_RUNNING){
      if(wifiJoining){wifiJoining=wifiPending=wifiSave=false;WiFi.setAutoReconnect(false);WiFi.disconnect();}
      wifiOffset=0;wifiFailure="";WiFi.mode(WIFI_STA);WiFi.scanDelete();
      if(x>=120){
        if(savedWifi.name[0]){
          WiFi.setAutoReconnect(false);WiFi.disconnect();
          ssid=savedWifi.name;joinKey=savedWifi.key;wifiSave=false;
          wifiRetries=0;wifiStarted=millis();wifiJoining=wifiPending=true;
        }else wifiFailure="Scan and select a network first";
      }else if(WiFi.scanNetworks(true)==WIFI_SCAN_FAILED)wifiFailure="Cannot start scan. Tap Scan again.";
      draw();
    }
  }
  if(page==19){aviStep();was=down;delay(1);return;}
  if(!aviActive && wifiPending && millis()-wifiStarted>=400){
    wifiPending=false;
    wifiReason.store(0);
    wifiStarted=millis();
    WiFi.setAutoReconnect(false);
    WiFi.begin(ssid.c_str(),joinKey.length()?joinKey.c_str():nullptr);
  }
  static bool connected=false;
  bool online=WiFi.status()==WL_CONNECTED;
  if(online&&!connected)configTzTime("CET-1CEST,M3.5.0,M10.5.0/3","pool.ntp.org","time.cloudflare.com","time.google.com");
  connected=online;
  if(wifiJoining && !wifiPending && online && WiFi.SSID()==ssid){
    WiFi.setAutoReconnect(true);
    if(wifiSave && WiFi.SSID()==ssid){
      SavedWifi next{};
      ssid.toCharArray(next.name,sizeof(next.name));joinKey.toCharArray(next.key,sizeof(next.key));
      if(memcmp(&savedWifi,&next,sizeof(next)) && wifiPrefs.putBytes("network",&next,sizeof(next))==sizeof(next))savedWifi=next;
    }
    wifiSave=wifiJoining=false;password="";joinKey="";
  }
  if(!aviActive && wifiJoining && !wifiPending && millis()-wifiStarted>=25000){
    auto status=WiFi.status();
    int reason=wifiReason.load();
    wifiFailure=status==WL_IDLE_STATUS && !reason ? "Timeout: no IP address yet" :
                reason==202||reason==204||reason==15||reason==23 ? "Auth failed: check WPA2/password" :
                reason==201||status==WL_NO_SSID_AVAIL?"Network not found (2.4 GHz?)":
                status==WL_CONNECT_FAILED?"Check password and WPA settings":
                "Timeout (Wi-Fi code "+String(reason)+")";
    WiFi.disconnect();
    if(!wifiRetries && reason!=202 && reason!=204 && reason!=15 && reason!=23){
      ++wifiRetries;wifiStarted=millis();wifiPending=true;
    }else wifiJoining=wifiPending=wifiSave=false;
  }
  if(page==8)lockClock();
  was=down;
  lcd.setTextColor(TFT_WHITE,0x0843);
  if(page==1){
    uint32_t s=running?(millis()-started)/1000:0;
    if(s!=shown){shown=s; char buf[24]; snprintf(buf,sizeof(buf),"%02lu:%02lu",(unsigned long)(s/60),(unsigned long)(s%60)); lcd.fillRect(0,94,240,30,0x0843); center(buf,120,97,1);}
  }
  if(page==2){
    static String previous;
    String msg=online?"Connected: "+WiFi.localIP().toString():wifiJoining?(wifiRetries?"Retrying...":"Connecting..."):wifiFailure.length()?wifiFailure:"Not connected";
    if(msg!=previous||lastScan==-99){previous=msg;lcd.setTextSize(1);lcd.fillRect(0,245,240,18,bg);lcd.setCursor(8,249);lcd.print(msg);}
    int n=WiFi.scanComplete();
    if(n!=lastScan){
      lastScan=n; lcd.fillRect(0,57,240,132,0x0843);
      if(n<=0) center(n==WIFI_SCAN_RUNNING?"Scanning...":n==0?"No networks":"Tap Scan",120,90,1);
      for(int i=0;wifiOffset+i<n && i<6;i++){lcd.setCursor(10,58+i*20);lcd.print(WiFi.SSID(wifiOffset+i).substring(0,32));}
      if(n>6){lcd.setCursor(10,179);lcd.print("< Prev                    Next >");}
    }
  }
  delay(down && !((page==8) || (page==1)) ? 20 : 8);
}
