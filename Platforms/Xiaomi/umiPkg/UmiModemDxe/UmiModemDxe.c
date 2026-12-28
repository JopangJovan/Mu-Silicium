/** @file
  Xiaomi Mi 10 (umi): starts the Snapdragon X55 (SDX55M) modem on PCIe2 and hands it over to Windows.

  Switches PCIe2 on, sends the modem firmware from the phone's own modem partition (read only) and shows the port to
  Windows once the modem system runs. If it does not start, it stays in reset and Windows does not see it. The log is
  an ACPI table (UMDM); with UMI_MODEM_LOG also a file on the EFI partition, written after every step.
  Values: Android kona-pcie.dtsi (pcie2), gcc-kona.c, pci-msm.c, kona.dtsi (qcom,mdm0).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/BaseMemoryLib.h>
#include <Library/CacheMaintenanceLib.h>
#include <Library/DebugLib.h>
#include <Library/IoLib.h>
#include <Library/PrintLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Library/UefiLib.h>
#include <Protocol/AcpiTable.h>
#include <Protocol/BlockIo.h>
#include <Protocol/DiskIo.h>
#include <Protocol/PartitionInfo.h>
#include <Protocol/SimpleFileSystem.h>
#include <IndustryStandard/Acpi.h>
#include "UmiModemPhy.h"
#pragma clang diagnostic ignored "-Wunused-function"
#pragma clang diagnostic ignored "-Wunused-variable"
#include "../Wlan/UmiWlanRpmh.inc"          /* the bounded RPMh request of the Wi-Fi start */

#define GCC         0x00100000U
#define PARF        0x01C10000U
#define PHY         0x01C16000U
#define DBI         0x64000000U
#define ATU         0x64001000U
#define CONF        0x64100000U
#define BAR0        0x64300000U
#define PIN(n)      (0x0F500000U + (n) * 0x1000U)   /* TLMM south */

#define PIN_MDM_ERRFATAL  1     /* modem -> phone */
#define PIN_MDM_STATUS    3     /* modem -> phone */
#define PIN_AP_STATUS     56    /* phone -> modem */
#define PIN_AP_ERRFATAL   57    /* phone -> modem */
#define PIN_PERST         85
#define PIN_CLKREQ        86
#define PIN_WAKE          87

#define SMMU        0x15000000U
#define SID         0x1D01U

#define WDT         0x17C10000U                     /* processor watchdog: 32765 Hz */

#define TRY(e)  do { Status = (e); if (EFI_ERROR (Status)) goto Fail; } while (0)

STATIC UINT8   mTable[sizeof (EFI_ACPI_DESCRIPTION_HEADER) + 12288];   /* the log is an ACPI table: Windows can read it */
#define mLog ((CHAR8 *)mTable + sizeof (EFI_ACPI_DESCRIPTION_HEADER))
#define LOG_SIZE 12288
STATIC UINTN   mLogLen;
STATIC BOOLEAN mDone;
STATIC BOOLEAN mQuiet;

/* Second copy in the RAM oops area (reserved, uncached): survives a reset, the next start shows it. */
#define KEEP        0xB0010000U
#define KEEP_SIZE   0x4000U
#define KEEP_MAGIC  0x4D494D55U

STATIC VOID
Keep (IN UINTN From)
{
  for (UINTN i = From; i < mLogLen; i++) {
    MmioWrite8 (KEEP + 16 + i, mLog[i]);
  }
  MmioWrite32 (KEEP + 4, (UINT32)mLogLen);
  MmioWrite32 (KEEP + 8, ~(UINT32)mLogLen);
  MmioWrite32 (KEEP, KEEP_MAGIC);
  MemoryFence ();
}

STATIC VOID
Report (IN CONST CHAR8 *Name, IN UINT32 Value)
{
  UINTN  From = mLogLen;

  if (!mQuiet && mLogLen < LOG_SIZE - 96) {
    mLogLen += AsciiSPrint (mLog + mLogLen, LOG_SIZE - mLogLen, "%a: %08x\r\n", Name, Value);
    Keep (From);
  }
}

/* Puts the log of an unfinished earlier start in front of this one. */
/* A read from the modem while the link is down can stop the processor: look at our own side first. */
STATIC BOOLEAN
LinkIsUp (VOID)
{
  UINT32  State = MmioRead32 (PARF + 0x1B0) & 0x3F;

  /* recovery, active or asleep (L0s, L1): the link still exists */
  return State >= 0x0D && State <= 0x14 && (MmioRead32 (DBI + 0x80) & BIT29) != 0;
}

STATIC UINT32
ModemRead (IN UINT32 Address)
{
  return LinkIsUp () ? MmioRead32 (Address) : MAX_UINT32;
}

STATIC VOID
Update (IN UINT32 Address, IN UINT32 Clear, IN UINT32 Set)
{
  MmioWrite32 (Address, (MmioRead32 (Address) & ~Clear) | Set);
  MemoryFence ();
}

STATIC EFI_STATUS
WaitBits (IN UINT32 Address, IN UINT32 Mask, IN UINT32 Wanted, IN UINT32 TimeoutUs)
{
  UINT32  Value = 0;

  for (UINT32 Us = 0; Us < TimeoutUs; Us += 10) {
    Value = MmioRead32 (Address);
    if ((Value & Mask) == Wanted) {
      return EFI_SUCCESS;
    }
    MicroSecondDelay (10);
  }

  Report ("timeout at", Address);
  Report ("  value", Value);
  return EFI_TIMEOUT;
}

STATIC VOID
PinOut (IN UINT32 Pin, IN BOOLEAN High, IN UINT32 Config)
{
  MmioWrite32 (PIN (Pin) + 4, High ? BIT1 : 0);   /* level before direction: no glitch */
  Update (PIN (Pin), 0x3FF, Config | BIT9);
}

STATIC EFI_STATUS
SetSource (IN UINT32 Cmd, IN UINT32 Config)
{
  Update (Cmd + 4, 0x371F, Config);
  Update (Cmd, 0, 1);
  return WaitBits (Cmd, 1, 0, 10000);
}

STATIC EFI_STATUS
Branch (IN UINT32 Offset)
{
  Update (GCC + Offset, 0, 1);
  return WaitBits (GCC + Offset, BIT31, 0, 10000);
}

STATIC EFI_STATUS
Clocks (VOID)
{
  STATIC CONST UINT32  Gates[]  = { 0x6010, 0x6014, 0x601C, 0x6024, 0x6028 };
  STATIC CONST UINT32  Resets[] = { 0x6000, 0x1F01C };
  EFI_STATUS           Status;

  Update (GCC + 0x6004, 7, 0);                                   /* power domain */
  MicroSecondDelay (1);
  TRY (WaitBits (GCC + 0x6004, BIT31, BIT31, 10000));
  TRY (SetSource (GCC + 0x6038, 1));                             /* AUX: 19.2 MHz */
  Update (GCC + 0x52018, 0, BIT0);                               /* GPLL0, already on */
  TRY (SetSource (GCC + 0x6F014, (1U << 8) | 11U));              /* PHY refgen 100 MHz, same value as the Wi-Fi port */
  TRY (Branch (0x8C00C));                                        /* reference clock to the modem */
  TRY (Branch (0x6F034));
  TRY (Branch (0x9000C));
  TRY (Branch (0x8D058));
  Update (GCC + 0x601C, 0x6000, 0);
  Update (GCC + 0x6014, 0x6002, 0);                              /* no hardware clock gating: the halt bit is a real answer */
  Update (GCC + 0x6024, BIT1, 0);
  Update (GCC + 0x602C, 0x6000, 0);
  Update (GCC + 0x52010, 0, BIT10 | BIT11 | BIT12 | BIT13 | BIT14);
  for (UINTN i = 0; i < ARRAY_SIZE (Gates); i++) {
    TRY (WaitBits (GCC + Gates[i], BIT31, 0, 10000));
  }
  for (UINTN i = 0; i < ARRAY_SIZE (Resets); i++) {
    Update (GCC + Resets[i], 0, 1);
    MicroSecondDelay (1000);
    Update (GCC + Resets[i], 1, 0);
  }
  MicroSecondDelay (1000);
  return EFI_SUCCESS;
Fail:
  return Status;
}

STATIC EFI_STATUS
LinkUp (VOID)
{
  EFI_STATUS  Status;
  UINT32      Offset, Header, Loops;

  MmioWrite32 (PARF + 0x1000, 4);              /* root complex */
  Update (PARF + 0x40, 1, 0);
  MmioWrite32 (PARF + 0x350, 0);
  MmioWrite32 (PARF, 0x365E);
  Update (PARF + 0x174, 0, BIT4);
  MmioWrite32 (PARF + 0x22C, 0);
  MmioWrite32 (PARF + 0x358, 0x04000000);
  MmioWrite32 (PARF + 0x3D4, 0x0A);            /* DMA looks into the processor caches, as for Wi-Fi */
  Update (PARF + 0x1A8, 0, BIT31);

  for (UINTN i = 0; i < ARRAY_SIZE (mPhy); i++) {
    MmioWrite32 (PHY + mPhy[i].Offset, mPhy[i].Value);
    if (mPhy[i].DelayUs) {
      MicroSecondDelay (mPhy[i].DelayUs);
    }
  }
  MicroSecondDelay (1000);
  Update (GCC + 0x52010, 0, BIT15);            /* pipe clock */
  TRY (WaitBits (PHY + 0xA14, BIT6, 0, 100000));
  Report ("PHY ready", MmioRead32 (PHY + 0xA14));

  MicroSecondDelay (10000);
  PinOut (PIN_PERST, TRUE, 0);
  MicroSecondDelay (1000);

  Update (DBI + 0x80C, 0x1F00, 0x200);         /* two lanes */
  MmioWrite32 (DBI + 0x8A8, 0x20);
  Update (DBI + 0x890, BIT0, 0);
  Update (DBI + 0x8BC, 0, BIT0);
  Update (DBI + 0x08, 0xFFFFFF00, 0x06040000);
  MmioWrite32 (DBI + 0x154, 0x55555555);
  /* The link does not come back from its sleep states on this phone: the next register access hangs the CPU.
     Windows only uses states that both ends offer, so the port stops offering L1 and the L1 substates. */
  Update (DBI + 0x7C, BIT10 | BIT11, 0);
  for (Offset = 0x100, Loops = 0; Offset != 0 && Loops < 32; Loops++) {
    Header = MmioRead32 (DBI + Offset);
    if ((Header & 0xFFFF) == 0x1E) {
      Update (DBI + Offset + 4, 0x1F, 0);
      Update (DBI + Offset + 8, 0xF, 0);
    }
    Offset = (Header >> 20) & 0xFFC;
  }
  Update (DBI + 0x8BC, BIT0, 0);
  Update (DBI + 0xA0, 0xF, 2);                 /* Gen2 is enough for a test */
  Update (DBI + 0x78, 0xFFFF7000, 0);          /* smallest read requests */
  Update (PARF + 0x1B0, 0, BIT8);              /* start link training */

  /* A cold modem needs some time after reset */
  Status = WaitBits (DBI + 0xF28, BIT10, BIT10, 1500000);
  Report ("LTSSM state", MmioRead32 (PARF + 0x1B0));
  if (EFI_ERROR (Status)) {
    goto Fail;
  }
  TRY (WaitBits (DBI + 0x80, BIT29, BIT29, 200000));
  for (UINTN Good = 0, i = 0; Good < 50 && i < 500; i++) {   /* 50 ms without a change of speed or width */
    Good = LinkIsUp () && (MmioRead32 (DBI + 0x80) & BIT27) == 0 ? Good + 1 : 0;
    MicroSecondDelay (1000);
  }
  MmioWrite32 (DBI + 0xB40, 0x14);                            /* AUX clock 19.2 MHz */
  Report ("link settled", MmioRead32 (PARF + 0x1B0));
  Report ("link status", MmioRead32 (DBI + 0x80));
  return EFI_SUCCESS;
Fail:
  return Status;
}

STATIC VOID
Outbound (IN UINT32 Index, IN UINT32 Type, IN UINT32 Start, IN UINT32 End, IN UINT32 Target)
{
  UINT32  A = ATU + Index * 0x200;

  MmioWrite32 (A + 4, 0);
  MmioWrite32 (A, Type);
  MmioWrite32 (A + 8, Start);
  MmioWrite32 (A + 12, 0);
  MmioWrite32 (A + 16, End);
  MmioWrite32 (A + 20, Target);
  MmioWrite32 (A + 24, 0);
  MmioWrite32 (A + 4, BIT31);
  WaitBits (A + 4, BIT31, BIT31, 1000);
}

STATIC EFI_STATUS
ReadModem (VOID)
{
  UINT32  Id = MAX_UINT32;
  UINT32  Bar, Command, Bhi, Length;

  MmioWrite32 (DBI + 0x18, 0x00010100);
  MmioWrite32 (DBI + 0x10, 0x64700000 | (MmioRead32 (DBI + 0x10) & 15));
  MmioWrite32 (DBI + 0x14, 0);
  MmioWrite32 (DBI + 0x1C, 0x000000F0);        /* no I/O window */
  MmioWrite32 (DBI + 0x20, 0x64306430);        /* bridge window: one MiB for the modem */
  MmioWrite32 (DBI + 0x24, 0x0000FFF0);        /* no prefetch window: everything else is DMA to RAM */
  MmioWrite32 (DBI + 0x28, 0);
  MmioWrite32 (DBI + 0x2C, 0);
  /* Only 01:00.0. No "CFG shift" as on PCIe0: it takes the bus from address bits 27:20, here 0x41, and the phone resets. */
  Outbound (0, 4, CONF, CONF + 0xFFF, 0x01000000);

  for (UINTN i = 0; i < 1000 && (Id == MAX_UINT32 || Id == 0); i++) {
    Id = MmioRead32 (CONF);
    MicroSecondDelay (1000);
  }
  Report ("PCI ID", Id);                       /* expected 030617cb */
  if (Id != 0x030617CB) {
    return EFI_NOT_FOUND;
  }

  Report ("class and revision", MmioRead32 (CONF + 8));
  Report ("subsystem", MmioRead32 (CONF + 0x2C));
  Command = MmioRead32 (CONF + 4) & 0xFFFF;
  MmioWrite32 (CONF + 4, (Command & ~7U) | BIT10);
  Bar = MmioRead32 (CONF + 0x10);
  MmioWrite32 (CONF + 0x10, 0xFFFFFFFF);
  Report ("BAR0", Bar);
  Report ("BAR0 size mask", MmioRead32 (CONF + 0x10));
  MmioWrite32 (CONF + 0x10, BAR0 | (Bar & 15));
  if ((Bar & 6) == 4) {
    MmioWrite32 (CONF + 0x14, 0);
  }
  Outbound (1, 0, BAR0, 0x67FFFFFF, BAR0);
  MmioWrite32 (DBI + 4, 2);                    /* memory decoding only, no DMA */
  MmioWrite32 (CONF + 4, (Command & ~7U) | BIT1 | BIT10);
  Report ("modem command", MmioRead32 (CONF + 4));

  Length = MmioRead32 (BAR0);
  Report ("MHI length", Length);
  Report ("MHI version", MmioRead32 (BAR0 + 8));
  Report ("MHI config", MmioRead32 (BAR0 + 0x10));
  Report ("MHI control", MmioRead32 (BAR0 + 0x38));
  Report ("MHI status", MmioRead32 (BAR0 + 0x48));
  Bhi = MmioRead32 (BAR0 + 0x28);
  Report ("BHI offset", Bhi);
  Report ("BHIE offset", MmioRead32 (BAR0 + 0x2C));
  if (Bhi >= 0x40 && Bhi < 0x1000 && (Bhi & 3) == 0) {
    Report ("BHI version minor", MmioRead32 (BAR0 + Bhi));
    Report ("BHI version major", MmioRead32 (BAR0 + Bhi + 4));
    Report ("boot stage (0=PBL 1=SBL 2=AMSS)", MmioRead32 (BAR0 + Bhi + 0x28));
    Report ("BHI status", MmioRead32 (BAR0 + Bhi + 0x2C));
  }
  return EFI_SUCCESS;
}

/* Bus node "SN12" (PCIe -> memory): without this vote DMA of the PCIe ports gets no answer. Kept on: no vote is taken away. */
STATIC EFI_STATUS
VoteMemoryPath (VOID)
{
  BOOLEAN     Interrupts;
  EFI_STATUS  Status;
  UINT32      Address = 0;
  UINT64      Start;

  if (MmioRead32 (DB_POINTER) != DB_BASE || MmioRead32 (DB_BASE + 4) != 0x0C0330DBU) {
    return EFI_UNSUPPORTED;
  }
  for (UINT32 Group = 0; Group < 8 && Address == 0; Group++) {
    UINT32  Header = DB_BASE + 8 + Group * 16;
    UINT32  Offset = MmioRead16 (Header + 2);
    UINT32  Count  = MmioRead16 (Header + 6);

    if (MmioRead16 (Header) == 0) {
      break;
    }
    if ((Offset & 3) != 0 || Offset > DB_SIZE - DB_DATA || Count > (DB_SIZE - DB_DATA - Offset) / 24) {
      return EFI_COMPROMISED_DATA;
    }
    for (UINT32 i = 0; i < Count; i++) {
      UINT32  Entry = DB_BASE + DB_DATA + Offset + i * 24;
      if (MmioRead32 (Entry) == SIGNATURE_32 ('S', 'N', '1', '2') && MmioRead32 (Entry + 4) == 0) {
        Address = MmioRead32 (Entry + 16);
        break;
      }
    }
  }
  Report ("SN12 address", Address);
  if ((Address >> 16) != 5) {                         /* 5 = bus clock manager */
    return EFI_NOT_FOUND;
  }

  Interrupts = SaveAndDisableInterrupts ();
  Start      = GetPerformanceCounter ();
  mInCall    = TRUE;
  mAddress   = Address;
  Status     = SendVote (BIT30 | BIT29 | (100U << 14) | 100U, TRUE, Start);   /* commit, valid, average, peak */
  if (EFI_ERROR (Status) && mSlotOwned && !mInFlight) {
    (VOID)RestoreSlot (Start);
  }
  Status = EndCall (Status, Interrupts);
  Report ("SN12 vote", (UINT32)Status);
  return Status;
}

STATIC UINT32  mContext = SMMU + 0xC0000;   /* SMMU registers of our context */

/* PCIe requester 01:00.0 = SMMU stream 0x1D01. Same method as the Wi-Fi port: a context with translation off. */
STATIC EFI_STATUS
AllowDma (VOID)
{
  STATIC BOOLEAN  Used[256];
  UINT32          Idr1  = MmioRead32 (SMMU + 0x24);
  UINT32          Num   = MmioRead32 (SMMU + 0x20) & 0xFF;
  UINT32          Page  = (Idr1 >> 31) ? 0x10000U : 0x1000U;
  UINT32          Pages = 2U << ((Idr1 >> 28) & 7);
  UINT32          Free  = MAX_UINT32;
  UINT32          Cb, CbBase = 0, Smr;
  UINT32          Route;
  UINT8           Hash = 0;

  /* requester -> stream table of the PCIe wrapper, index = CRC-8 of the requester */
  for (UINTN i = 0; i < 2; i++) {
    Hash ^= (i == 0) ? 1 : 0;
    for (UINTN Bit = 0; Bit < 8; Bit++) {
      Hash = (UINT8)((Hash << 1) ^ ((Hash & 0x80) ? 7 : 0));
    }
  }
  for (UINT32 i = 0; i < 256; i++) {
    MmioWrite32 (PARF + 0x2000 + 4 * i, 0);
  }
  Route = PARF + 0x2000 + 4 * Hash;
  MmioWrite32 (Route, 0x01000100);
  Report ("requester table", MmioRead32 (Route));
  Update (PARF + 0x2C00, 1, 0);

  for (UINT32 i = 0; i < Num && i < 128; i++) {
    Smr = MmioRead32 (SMMU + 0x800 + 4 * i);
    if (Smr & BIT31) {
      Used[MmioRead32 (SMMU + 0xC00 + 4 * i) & 0xFF] = TRUE;
      if (((Smr ^ SID) & 0x7FFF & ~(Smr >> 16)) == 0) {
        Report ("SMMU entry already there", Smr);
        return EFI_SUCCESS;
      }
    } else if (Free == MAX_UINT32) {
      Free = i;
    }
  }
  /* The first free context, below 9: Wi-Fi and the display take the next two, and 0xA to 0x38 belong to qcsmmu8250.sys, which
     does not start if one of them is taken (its table ends at 0x40, so nothing above either). */
  for (Cb = 0; Cb < 9; Cb++) {
    CbBase = (Pages + Cb) * Page;
    if (!Used[Cb] && (MmioRead32 (SMMU + CbBase) & 1) == 0) {
      break;
    }
  }
  if (Free == MAX_UINT32 || Cb >= 9) {
    Report ("no free SMMU context below 9", Cb);
    return EFI_OUT_OF_RESOURCES;
  }
  mContext = SMMU + CbBase;
  MmioWrite32 (SMMU + CbBase, 0);
  MmioWrite32 (SMMU + Page + 0x800 + 4 * Cb, 1);
  MmioWrite32 (SMMU + Page + 4 * Cb, 0x0F210000);
  MmioWrite32 (SMMU + 0xC00 + 4 * Free, Cb);
  MemoryFence ();
  MmioWrite32 (SMMU + 0x800 + 4 * Free, BIT31 | SID);
  MemoryFence ();
  Report ("SMMU entry", MmioRead32 (SMMU + 0x800 + 4 * Free));
  Report ("SMMU context", Cb);
  return EFI_SUCCESS;
}

/* The firmware files live on the phone's modem partition (FAT), which the boot does not open by itself. */
STATIC EFI_FILE_PROTOCOL *
OpenFirmwareFolder (VOID)
{
  EFI_HANDLE         *Handles;
  EFI_FILE_PROTOCOL  *Found = NULL;
  UINTN              Count;

  if (!EFI_ERROR (gBS->LocateHandleBuffer (ByProtocol, &gEfiBlockIoProtocolGuid, NULL, &Count, &Handles))) {
    Report ("block devices", (UINT32)Count);
    for (UINTN i = 0; i < Count; i++) {
      gBS->ConnectController (Handles[i], NULL, NULL, FALSE);
    }
    gBS->FreePool (Handles);
  }
  if (EFI_ERROR (gBS->LocateHandleBuffer (ByProtocol, &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles))) {
    return NULL;
  }
  Report ("file systems", (UINT32)Count);
  for (UINTN i = 0; i < Count && Found == NULL; i++) {
    EFI_SIMPLE_FILE_SYSTEM_PROTOCOL  *Fs;
    EFI_FILE_PROTOCOL                *Root;

    if (EFI_ERROR (gBS->HandleProtocol (Handles[i], &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs)) ||
        EFI_ERROR (Fs->OpenVolume (Fs, &Root))) {
      continue;
    }
    if (EFI_ERROR (Root->Open (Root, &Found, L"\\image\\sdx55m", EFI_FILE_MODE_READ, 0))) {
      Found = NULL;
    }
    Root->Close (Root);
  }
  gBS->FreePool (Handles);
  return Found;
}

/* Whole file into memory below 4 GiB, written back to RAM for the modem. */
STATIC EFI_STATUS
LoadFile (IN EFI_FILE_PROTOCOL *Folder, IN CHAR16 *Name, OUT EFI_PHYSICAL_ADDRESS *Address, OUT UINTN *Size)
{
  EFI_FILE_PROTOCOL  *File;
  EFI_STATUS         Status;
  UINT64             End;

  Status = Folder->Open (Folder, &File, Name, EFI_FILE_MODE_READ, 0);
  if (EFI_ERROR (Status)) {
    return Status;
  }
  File->SetPosition (File, MAX_UINT64);
  File->GetPosition (File, &End);
  File->SetPosition (File, 0);
  *Address = MAX_UINT32;
  *Size    = (UINTN)End;
  Status   = gBS->AllocatePages (AllocateMaxAddress, EfiBootServicesData, EFI_SIZE_TO_PAGES (*Size), Address);
  if (!EFI_ERROR (Status)) {
    Status = File->Read (File, Size, (VOID *)(UINTN)*Address);
    if (!EFI_ERROR (Status) && *Size != End) {
      Status = EFI_END_OF_FILE;
    }
    WriteBackInvalidateDataCacheRange ((VOID *)(UINTN)*Address, *Size);
  }
  File->Close (File);
  return Status;
}

/* What both ends of the link say about failed memory reads. */
STATIC VOID
LinkErrors (IN CONST CHAR8 *Who, IN UINT32 Config)
{
  UINT32  Offset, Value;

  Report (Who, 0);
  Report ("  command/status", MmioRead32 (Config + 4));
  Offset = MmioRead32 (Config + 0x34) & 0xFC;
  for (UINTN i = 0; i < 16 && Offset >= 0x40; i++) {
    Value = MmioRead32 (Config + Offset);
    if ((Value & 0xFF) == 0x10) {
      Report ("  device control/status", MmioRead32 (Config + Offset + 8));
      Report ("  link control/status", MmioRead32 (Config + Offset + 0x10));
    }
    Offset = (Value >> 8) & 0xFC;
  }
  Offset = 0x100;
  for (UINTN i = 0; i < 24 && Offset >= 0x100; i++) {
    Value = MmioRead32 (Config + Offset);
    if ((Value & 0xFFFF) == 1) {
      Report ("  errors, serious (4000 = read got no answer)", MmioRead32 (Config + Offset + 4));
      Report ("  errors, corrected", MmioRead32 (Config + Offset + 0x10));
      for (UINT32 k = 0; k < 4; k++) {
        Report ("  header of failed packet", MmioRead32 (Config + Offset + 0x1C + 4 * k));
      }
    }
    Offset = (Value >> 20) & 0xFFC;
  }
}

STATIC EFI_STATUS __attribute__((unused))
SendSbl (IN EFI_PHYSICAL_ADDRESS Address, IN UINTN Size)
{
  UINT32  Bhi = BAR0 + MmioRead32 (BAR0 + 0x28);
  UINT32  Value = 0, Stage = 0, Last = 0, Offset;
  UINT32  Ms;

  for (UINTN i = 0; i < 6; i++) {
    Report ("chip ID words", MmioRead32 (Bhi + 0x4C + 4 * (UINT32)i));
  }
  MmioWrite32 (DBI + 4, BIT1 | BIT2);
  MmioWrite32 (CONF + 4, (MmioRead32 (CONF + 4) & 0xFFF8) | BIT1 | BIT2 | BIT10);   /* DMA on */

  MmioWrite32 (Bhi + 0x20, 0);
  MmioWrite32 (Bhi + 0x2C, 0);
  MmioWrite32 (Bhi + 0x0C, (UINT32)(Address >> 32));
  MmioWrite32 (Bhi + 0x08, (UINT32)Address);
  MmioWrite32 (Bhi + 0x10, (UINT32)Size);
  MemoryFence ();
  MmioWrite32 (Bhi + 0x18, 0x00554D49);
  MemoryFence ();
  Report ("sbl1 sent from", (UINT32)Address);
  for (Ms = 0; Ms < 3000; Ms++) {
    if (!LinkIsUp ()) {
      Report ("link down after ms", Ms);
      Report ("  link state", MmioRead32 (PARF + 0x1B0));
      Value = 0;
      break;
    }
    Value = MmioRead32 (Bhi + 0x2C);
    if (Value == MAX_UINT32 || (Value >> 30) != 0) {
      break;
    }
    MicroSecondDelay (1000);
  }
  Report ("sbl1 transfer status (8.. = done)", Value);
  Report ("sbl1 transfer ms", Ms);
  Report ("SMMU fault status", MmioRead32 (SMMU + 0x48));
  Report ("SMMU context fault status", MmioRead32 (mContext + 0x58));
  if (LinkIsUp ()) {
    LinkErrors ("modem side", CONF);
  }
  LinkErrors ("phone side", DBI);
  Report ("register block after the transfer", ModemRead (BAR0 + 0x28));
  if ((Value >> 30) == 3 && Value != MAX_UINT32) {
    for (UINT32 i = 0x30; i <= 0x3C; i += 4) {
      Report ("BHI error word", ModemRead (Bhi + i));
    }
    return EFI_DEVICE_ERROR;
  }

  /* The new boot stage: watch only our side of the link for a moment, then ask the modem. */
  for (Ms = 0; Ms < 4000; Ms += 5) {
    UINT32  State = MmioRead32 (PARF + 0x1B0);
    if (State != Last) {
      Report ("link state", State);
      Report ("  after ms", Ms);
      Last = State;
    }
    if (Ms >= 500 && LinkIsUp ()) {
      Report ("modem ID", ModemRead (CONF));
      Report ("modem command", ModemRead (CONF + 4));
      Offset = ModemRead (BAR0 + 0x28);
      Stage  = (Offset >= 0x40 && Offset < 0xF00 && (Offset & 3) == 0) ? ModemRead (BAR0 + Offset + 0x28) : MAX_UINT32;
      Report ("register block", Offset);
      Report ("boot stage", Stage);
      if (Stage == 1) {
        break;
      }
      MicroSecondDelay (495000);
      Ms += 495;
    }
    MicroSecondDelay (5000);
  }
  for (UINT32 i = 0; i < 0x200; i += 4) {
    Value = ModemRead (BAR0 + i);
    if (Value != 0) {
      CHAR8  Name[24];
      AsciiSPrint (Name, sizeof (Name), "  register %03x", i);
      Report (Name, Value);
    }
  }
  Report ("MHI length", ModemRead (BAR0));
  Report ("MHI version", ModemRead (BAR0 + 8));
  Report ("MHI config", ModemRead (BAR0 + 0x10));
  Report ("channel doorbells at", ModemRead (BAR0 + 0x18));
  Report ("event doorbells at", ModemRead (BAR0 + 0x20));
  Report ("MHI control", ModemRead (BAR0 + 0x38));
  Report ("MHI status", ModemRead (BAR0 + 0x48));
  return Stage == 1 ? EFI_SUCCESS : EFI_TIMEOUT;
}

/* PMIC bus (SPMI arbiter version 5), as in Linux spmi-pmic-arb.c. Only the modem's own power chip, address 8. */
#define SPMI_CORE   0x0C440000U
#define SPMI_WRITE  0x0C600000U
#define SPMI_READ   0x0E600000U
#define SPMI_OWNER  0x0C40A700U
#define MODEM_PMIC  8U

STATIC UINT32
SpmiChannel (IN UINT32 Register, IN BOOLEAN Write)
{
  UINT32  Ppid  = (MODEM_PMIC << 8) | (Register >> 8);
  UINT32  Found = MAX_UINT32;

  for (UINT32 i = 0; i < 512; i++) {
    UINT32  Map = MmioRead32 (SPMI_CORE + 0x900 + 4 * i);
    if (Map == 0 || ((Map >> 8) & 0xFFF) != Ppid) {
      continue;
    }
    if ((MmioRead32 (SPMI_OWNER + 4 * i) & 7) == 0) {
      return i;                                       /* ours: may write */
    }
    Found = i;
  }
  return Write ? MAX_UINT32 : Found;
}

STATIC EFI_STATUS
SpmiAccess (IN UINT32 Register, IN OUT UINT32 *Value, IN BOOLEAN Write)
{
  UINT32      Channel = SpmiChannel (Register, Write);
  UINT32      Base, State = 0;
  EFI_STATUS  Status  = EFI_TIMEOUT;
  BOOLEAN     Interrupts;

  if (Channel == MAX_UINT32) {
    return EFI_ACCESS_DENIED;
  }
  Base       = Write ? SPMI_WRITE + 0x10000 * Channel : SPMI_READ + 0x80 * Channel;
  Interrupts = SaveAndDisableInterrupts ();
  if (Write) {
    MmioWrite32 (Base + 0x10, *Value & 0xFF);
    MemoryFence ();
  }
  MmioWrite32 (Base, ((Write ? 0U : 1U) << 27) | ((Register & 0xFF) << 4));
  for (UINTN i = 0; i < 1000; i++) {
    State = MmioRead32 (Base + 8);
    if (State & 1) {
      Status = (State & 0xE) ? EFI_DEVICE_ERROR : EFI_SUCCESS;
      break;
    }
    MicroSecondDelay (1);
  }
  if (!Write && !EFI_ERROR (Status)) {
    *Value = MmioRead32 (Base + 0x18) & 0xFF;
  }
  SetInterruptState (Interrupts);
  return Status;
}

/* Android's reset before every load: esoc-mdm-pon.c, qpnp_pon_modem_pwr_off(warm reset). */
STATIC EFI_STATUS
ResetModem (VOID)
{
  STATIC CONST UINT16  Info[] = { 0x104, 0x105, 0x804, 0x805, 0x808, 0x862, 0x863 };
  EFI_STATUS           Status;
  UINT32               Value, Type = 0;

  Report ("PMIC bus version", MmioRead32 (SPMI_CORE));
  if ((MmioRead32 (SPMI_CORE) >> 28) != 5) {
    return EFI_UNSUPPORTED;
  }
  for (UINTN i = 0; i < ARRAY_SIZE (Info); i++) {
    Value  = 0;
    Status = SpmiAccess (Info[i], &Value, FALSE);
    Report ("  modem PMIC register", Info[i]);
    Report (EFI_ERROR (Status) ? "    failed" : "    value", EFI_ERROR (Status) ? (UINT32)Status : Value);
    if (Info[i] == 0x804 && !EFI_ERROR (Status)) {
      Type = Value;
    }
  }
  if (Type != 1) {                                    /* 1 = power-on controller */
    return EFI_NOT_FOUND;
  }
  Value = 0;
  TRY (SpmiAccess (0x863, &Value, TRUE));
  MicroSecondDelay (500);
  Value = 1;                                          /* warm reset */
  TRY (SpmiAccess (0x862, &Value, TRUE));
  Value = 0x80;
  TRY (SpmiAccess (0x863, &Value, TRUE));
  MicroSecondDelay (500);
  Value = 0xA5;
  TRY (SpmiAccess (0x864, &Value, TRUE));
  MicroSecondDelay (150000);
  return EFI_SUCCESS;
Fail:
  return Status;
}

/* MSI on, as in Android before the load. The modem system remembers the address and number it finds when it starts and
   ignores later changes, so these must be what Windows assigns: GIC message register, interrupts 0x330..0x33F
   (seen in Windows in the modem's MSI capability). UEFI itself does not enable these interrupts. */
#define MSI_ADDRESS  0x17A10040
#define MSI_NUMBER   0x330

STATIC VOID
EnableMsi (VOID)
{
  UINT32  Offset = MmioRead32 (CONF + 0x34) & 0xFC;
  UINT32  Value;

  for (UINTN i = 0; i < 16 && Offset >= 0x40; i++) {
    Value = MmioRead32 (CONF + Offset);
    if ((Value & 0xFF) == 5) {
      MmioWrite32 (CONF + Offset + 4, MSI_ADDRESS);
      if (Value & BIT23) {
        MmioWrite32 (CONF + Offset + 8, 0);
        MmioWrite32 (CONF + Offset + 12, MSI_NUMBER);
      } else {
        MmioWrite32 (CONF + Offset + 8, MSI_NUMBER);
      }
      MmioWrite32 (CONF + Offset, (Value & 0xFF8FFFFF) | (4 << 20) | BIT16);
      Report ("  MSI", MmioRead32 (CONF + Offset));
      return;
    }
    Offset = (Value >> 8) & 0xFC;
  }
}

/* One BHI transfer from the first boot stage. Prints status, time in units of 100 us and the four error words. */
STATIC VOID
TryImage (IN CONST CHAR8 *Name, IN EFI_PHYSICAL_ADDRESS Address, IN UINTN Size)
{
  EFI_STATUS  Status;
  UINT32      Bhi, Value = 0, Ticks;

  mQuiet = TRUE;
  MmioWrite32 (WDT + 0x04, 1);
  PinOut (PIN_PERST, FALSE, 1);
  MicroSecondDelay (20000);
  Status = Clocks ();
  if (!EFI_ERROR (Status)) {
    Status = LinkUp ();
  }
  if (!EFI_ERROR (Status)) {
    Status = ReadModem ();
  }
  if (!EFI_ERROR (Status)) {
    Status = AllowDma ();
  }
  mQuiet = FALSE;
  Report (Name, (UINT32)Status);
  if (EFI_ERROR (Status)) {
    return;
  }
  Bhi = BAR0 + ModemRead (BAR0 + 0x28);
  if ((Bhi & 0xF03) != 0x100) {
    Report ("  register block", Bhi);
    return;
  }
  EnableMsi ();
  Report ("  stage and status before", ModemRead (Bhi + 0x28) | ModemRead (Bhi + 0x2C));
  MmioWrite32 (DBI + 4, BIT1 | BIT2);
  MmioWrite32 (CONF + 4, (MmioRead32 (CONF + 4) & 0xFFF8) | BIT1 | BIT2 | BIT10);
  MmioWrite32 (Bhi + 0x20, 0);
  MmioWrite32 (Bhi + 0x2C, 0);
  MmioWrite32 (Bhi + 0x0C, (UINT32)(Address >> 32));
  MmioWrite32 (Bhi + 0x08, (UINT32)Address);
  MmioWrite32 (Bhi + 0x10, (UINT32)Size);
  MemoryFence ();
  MmioWrite32 (Bhi + 0x18, 0x00554D49);
  MemoryFence ();
  for (Ticks = 0; Ticks < 10000; Ticks++) {
    Value = ModemRead (Bhi + 0x2C);
    if (!LinkIsUp () || (Value >> 30) != 0) {
      break;
    }
    MicroSecondDelay (100);
  }
  Report ("  status", Value);
  Report ("  after x 100 us", Ticks);
  Report ("  link", MmioRead32 (PARF + 0x1B0));
  for (UINT32 Ms = 0, Last = 0x55; Ms < 4000; Ms += 10) {
    UINT32  Now = (MmioRead32 (PARF + 0x1B0) << 16);
    if (LinkIsUp ()) {
      Now |= (ModemRead (Bhi + 0x28) & 0xFF) | (ModemRead (Bhi + 0x2C) >> 30 << 8);
    }
    if (Now != Last) {
      Report ("  link state, transfer state, boot stage", Now);
      Report ("    after ms", Ms);
      Last = Now;
    }
    if ((Now & 0xFF) == 1 && (ModemRead (BAR0 + 0x48) & 1) != 0) {
      break;
    }
    MicroSecondDelay (10000);
  }
  for (UINT32 i = 0x28; i <= 0x3C; i += 4) {
    Report ("  word", ModemRead (Bhi + i));
  }
  Report ("  MHI length", ModemRead (BAR0));
  Report ("  MHI version", ModemRead (BAR0 + 8));
  Report ("  MHI config", ModemRead (BAR0 + 0x10));
  Report ("  MHI control", ModemRead (BAR0 + 0x38));
  Report ("  MHI status", ModemRead (BAR0 + 0x48));
}

#include "UmiSahara.inc"

STATIC VOID
Pins (IN CONST CHAR8 *When)
{
  Report (When, ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) << 4) | (MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1));
}

/* ACPI table "UMDM": the log without using the storage. A second call replaces the first table. */
STATIC VOID
PublishLog (VOID)
{
  STATIC UINTN                 Key;
  EFI_ACPI_TABLE_PROTOCOL      *Acpi;
  EFI_ACPI_DESCRIPTION_HEADER  *Header = (VOID *)mTable;

  if (EFI_ERROR (gBS->LocateProtocol (&gEfiAcpiTableProtocolGuid, NULL, (VOID **)&Acpi))) {
    return;
  }
  if (Key != 0) {
    Acpi->UninstallAcpiTable (Acpi, Key);
    Key = 0;
  }
  Header->Signature = SIGNATURE_32 ('U', 'M', 'D', 'M');
  Header->Length    = (UINT32)(sizeof (*Header) + mLogLen);
  Header->Revision  = 1;
  CopyMem (Header->OemId, "XIAOMI", 6);
  Header->OemTableId      = SIGNATURE_64 ('U', 'M', 'I', 'M', 'O', 'D', 'E', 'M');
  Header->OemRevision     = 1;
  Header->CreatorId       = SIGNATURE_32 ('U', 'M', 'I', ' ');
  Header->CreatorRevision = 1;
  Acpi->InstallAcpiTable (Acpi, mTable, Header->Length, &Key);
}

/* umi-modem.run exists on the EFI partition while the modem is being started; if it is still there, the phone reset
   during the start before and this start leaves the modem alone. */
STATIC EFI_FILE_PROTOCOL  *mEsp;

STATIC VOID
OpenEsp (VOID)
{
  EFI_HANDLE  *Handles;
  UINTN       Count;

  if (EFI_ERROR (gBS->LocateHandleBuffer (ByProtocol, &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles))) {
    return;
  }
  for (UINTN i = 0; i < Count && mEsp == NULL; i++) {
    EFI_SIMPLE_FILE_SYSTEM_PROTOCOL  *Fs;
    EFI_FILE_PROTOCOL                *Root, *Tag;

    if (EFI_ERROR (gBS->HandleProtocol (Handles[i], &gEfiSimpleFileSystemProtocolGuid, (VOID **)&Fs)) ||
        EFI_ERROR (Fs->OpenVolume (Fs, &Root))) {
      continue;
    }
    if (!EFI_ERROR (Root->Open (Root, &Tag, L"\\UMI_ESP_TARGET.TAG", EFI_FILE_MODE_READ, 0))) {
      Tag->Close (Tag);
      mEsp = Root;
    } else {
      Root->Close (Root);
    }
  }
  gBS->FreePool (Handles);
}

STATIC VOID
SaveFile (IN CHAR16 *Name, IN VOID *Data, IN UINTN Length)
{
  EFI_FILE_PROTOCOL  *File;

  if (mEsp == NULL) {
    return;
  }
  if (!EFI_ERROR (mEsp->Open (mEsp, &File, Name, EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0))) {
    File->Delete (File);
  }
  if (Data != NULL &&
      !EFI_ERROR (mEsp->Open (mEsp, &File, Name, EFI_FILE_MODE_CREATE | EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0))) {
    File->Write (File, &Length, Data);
    File->Flush (File);
    File->Close (File);
  }
}

STATIC VOID
Step (IN CONST CHAR8 *Name)
{
  Report (Name, 0);
  MmioWrite32 (WDT + 0x04, 1);
#ifdef UMI_MODEM_LOG
  SaveFile (L"\\umi-modem.log", mLog, mLogLen);
  MmioWrite32 (WDT + 0x04, 1);
#endif
}

STATIC BOOLEAN
FileExists (IN CHAR16 *Name)
{
  EFI_FILE_PROTOCOL  *File;

  if (mEsp == NULL || EFI_ERROR (mEsp->Open (mEsp, &File, Name, EFI_FILE_MODE_READ, 0))) {
    return FALSE;
  }
  File->Close (File);
  return TRUE;
}

/* TRUE = the start before did not finish. Its Wi-Fi log is copied, because UmiWlan writes a new one in a moment. */
STATIC BOOLEAN
LastStartFailed (VOID)
{
  STATIC UINT8       Old[32768];
  EFI_FILE_PROTOCOL  *File;
  UINTN              Length = sizeof (Old);

  if (mEsp == NULL || EFI_ERROR (mEsp->Open (mEsp, &File, L"\\umi-modem.run", EFI_FILE_MODE_READ, 0))) {
    return FALSE;
  }
  File->Close (File);
  if (!EFI_ERROR (mEsp->Open (mEsp, &File, L"\\umi-wlan-uefi.log", EFI_FILE_MODE_READ, 0))) {
    if (!EFI_ERROR (File->Read (File, &Length, Old))) {
      SaveFile (L"\\umi-wlan-before.log", Old, Length);
    }
    File->Close (File);
  }
  SaveFile (L"\\umi-modem.run", NULL, 0);
  return TRUE;
}

/* Watches pins and link only: no access to the modem, which could hang if the link goes away. */
STATIC VOID
Watch (IN UINT32 Milliseconds)
{
  UINT32  Before = 0, Lines = 0, Value;

  for (UINT32 Ms = 0; Ms < Milliseconds; Ms++) {
    Value = ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) << 28) | ((MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) << 24) |
            ((MmioRead32 (PARF + 0x1B0) & 0x3F) << 16) | (MmioRead32 (DBI + 0x80) >> 16);
    if (Value != Before && Lines++ < 12) {
      Report ("  status/errfatal/link/link status", Value);
      Report ("    ms", Ms);
      Before = Value;
    }
    if (Ms % 1000 == 0) {
      MmioWrite32 (WDT + 0x04, 1);
    }
    MicroSecondDelay (1000);
  }
}

/* DSDT, Name (PRP2, value): 1 = Windows sees the port. Anything else = no such device. */
STATIC VOID
ShowPort (IN UINT32 Value)
{
  EFI_ACPI_DESCRIPTION_HEADER                 *Dsdt = NULL;
  EFI_ACPI_6_4_FIXED_ACPI_DESCRIPTION_TABLE   *Fadt;
  UINT8                                       *Byte;

  Fadt = (VOID *)EfiLocateFirstAcpiTable (EFI_ACPI_6_4_FIXED_ACPI_DESCRIPTION_TABLE_SIGNATURE);
  if (Fadt != NULL) {
    Dsdt = (VOID *)(UINTN)(Fadt->XDsdt != 0 ? Fadt->XDsdt : Fadt->Dsdt);
  }
  if (Dsdt == NULL) {
    Report ("no DSDT", 0);
    return;
  }
  Byte = (UINT8 *)Dsdt;
  for (UINT32 i = sizeof (*Dsdt); i + 10 < Dsdt->Length; i++) {
    if (Byte[i] == 0x08 && CompareMem (Byte + i + 1, "PRP2", 4) == 0 && Byte[i + 5] == 0x0C) {
      WriteUnaligned32 ((UINT32 *)(Byte + i + 6), Value);
      Dsdt->Checksum = 0;
      Dsdt->Checksum = CalculateCheckSum8 (Byte, Dsdt->Length);
      Report ("port shown to Windows", Value);
      return;
    }
  }
  Report ("no PRP2", 0);
}

/* The state at the last moment of UEFI (after UmiWlan and the Windows loader) goes into the ACPI table: "at exit: " + 4 numbers. */
STATIC CHAR8                        *mExitText;
STATIC EFI_ACPI_DESCRIPTION_HEADER  *mExitTable;

STATIC VOID EFIAPI
OnExit (IN EFI_EVENT Event, IN VOID *Context)
{
  UINT32  Values[4];

  Values[0] = ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) << 4) | (MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1);
  Values[1] = MmioRead32 (PARF + 0x1B0);
  Values[2] = MmioRead32 (DBI + 0x80);
  Values[3] = (UINT32)(GetPerformanceCounter () / 19200);
  for (UINTN i = 0; i < 4 && mExitText != NULL; i++) {
    for (UINTN k = 0; k < 8; k++) {
      mExitText[9 * i + k] = "0123456789abcdef"[(Values[i] >> (28 - 4 * k)) & 15];
    }
  }
  if (mExitTable != NULL) {
    mExitTable->Checksum = 0;
    mExitTable->Checksum = CalculateCheckSum8 ((UINT8 *)mExitTable, mExitTable->Length);
  }
}

/* Every 100 ms until Windows takes over: changes of pins and link go to the log on the EFI partition at once. */
STATIC VOID EFIAPI
OnTimer (IN EFI_EVENT Event, IN VOID *Context)
{
  STATIC UINT32  Before = MAX_UINT32, Lines, Ticks;
  UINT32         State = MmioRead32 (PARF + 0x1B0) & 0x3F;
  UINT32         Now;

  if (State >= 0x0D && State <= 0x14) {
    State = 0x11;
  }
  Now = ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) << 16) | ((MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) << 20) | State |
        ((MmioRead32 (PARF + 0x1B0) & 0x700));
  if ((Now != Before && Lines < 30) || ++Ticks % 20 == 0) {
    Report ("  watch: error/status | link", Now);
    Report ("    ms since power on", (UINT32)(GetPerformanceCounter () / 19200));
    SaveFile (L"\\umi-modem.log", mLog, mLogLen);
    Before = Now;
    Lines++;
  }
}

STATIC VOID
PrepareExit (VOID)
{
  EFI_EVENT                    Event;
  EFI_ACPI_DESCRIPTION_HEADER  *Table;

  Report ("now, ms since power on", (UINT32)(GetPerformanceCounter () / 19200));
  mLogLen += AsciiSPrint (mLog + mLogLen, LOG_SIZE - mLogLen, "at exit: -------- -------- -------- -------- (pins, link, link status, ms)\r\n");
  PublishLog ();
  Table = (VOID *)EfiLocateFirstAcpiTable (SIGNATURE_32 ('U', 'M', 'D', 'M'));
  for (UINT32 i = 0; Table != NULL && i + 48 < Table->Length; i++) {
    if (CompareMem ((UINT8 *)Table + i, "at exit: ", 9) == 0) {
      mExitText  = (CHAR8 *)Table + i + 9;
      mExitTable = Table;
    }
  }
  gBS->CreateEvent (EVT_SIGNAL_EXIT_BOOT_SERVICES, TPL_NOTIFY, OnExit, NULL, &Event);
#ifdef UMI_MODEM_LOG
  if (!EFI_ERROR (gBS->CreateEvent (EVT_TIMER | EVT_NOTIFY_SIGNAL, TPL_CALLBACK, OnTimer, NULL, &Event))) {
    gBS->SetTimer (Event, TimerPeriodic, 1000000);
  }
#endif
}

/* The modem system runs and stays on: stop our connection and give Windows a port with DMA off. */
STATIC VOID
HandOver (VOID)
{
  UINT32  Offset, Value;

  Step ("hand-over 1: our interrupt messages off");
  Offset = MmioRead32 (CONF + 0x34) & 0xFC;
  for (UINTN i = 0; i < 16 && Offset >= 0x40; i++) {
    Value = MmioRead32 (CONF + Offset);
    if ((Value & 0xFF) == 5) {
      MmioWrite32 (CONF + Offset, Value & ~BIT16);
    }
    Offset = (Value >> 8) & 0xFC;
  }
  Step ("hand-over 2: DMA off");
  MmioWrite32 (CONF + 4, BIT1 | BIT10);
  MmioWrite32 (DBI + 4, BIT1 | BIT2);
  Report ("  modem command", MmioRead32 (CONF + 4));
  Report ("  port command", MmioRead32 (DBI + 4));
  Report ("  port link abilities (bits 10, 11 = sleep states)", MmioRead32 (DBI + 0x7C));
  Watch (20);
}

/* If the test hangs on a register, the watchdog restarts the phone after 15 seconds. */
STATIC VOID
Watchdog (IN BOOLEAN On)
{
  STATIC UINT32  Enable, Bark, Bite;

  if (On) {
    Enable = MmioRead32 (WDT + 0x08);
    Bark   = MmioRead32 (WDT + 0x10);
    Bite   = MmioRead32 (WDT + 0x14);
    MmioWrite32 (WDT + 0x08, 0);
    MmioWrite32 (WDT + 0x10, 14 * 32765);
    MmioWrite32 (WDT + 0x14, 15 * 32765);
    MmioWrite32 (WDT + 0x04, 1);
    MmioWrite32 (WDT + 0x08, 1);
  } else {
    MmioWrite32 (WDT + 0x04, 1);
    MmioWrite32 (WDT + 0x08, 0);
    MmioWrite32 (WDT + 0x10, Bark);
    MmioWrite32 (WDT + 0x14, Bite);
    MmioWrite32 (WDT + 0x08, Enable);
  }
  MemoryFence ();
}

/* \\umi-modem.install on the EFI partition: only show the port, the modem gets no firmware. For the first driver installation. */
STATIC BOOLEAN  mInstall;

/* One complete start: reset, link, boot loader, all images, modem system. */
STATIC EFI_STATUS
StartModem (IN EFI_FILE_PROTOCOL *Folder, IN EFI_PHYSICAL_ADDRESS Sbl, IN UINTN SblSize)
{
  EFI_STATUS  Status;

  mCmdNext = mTxNext = mRxNext = mTxDone = mCmdDone = mCmdCode = mRxHead = mRxTail = 0;
  PinOut (PIN_PERST, FALSE, 1);
  Update (PIN (PIN_CLKREQ), 0x3FF, (1U << 2) | 3);
  Update (PIN (PIN_WAKE), 0x3FF, 3);
  PinOut (PIN_AP_ERRFATAL, FALSE, 7U << 6);
  PinOut (PIN_AP_STATUS, FALSE, 7U << 6);
  Report ("modem reset", (UINT32)ResetModem ());
  PinOut (PIN_AP_STATUS, TRUE, 7U << 6);              /* phone is ready */
  MicroSecondDelay (1000);

  TRY (Clocks ());
  Report ("clocks on", MmioRead32 (GCC + 0x6004));
  Step ("link");
  TRY (LinkUp ());
  Step ("PCI config");
  TRY (ReadModem ());
  if (Sbl != 0) {
    Step ("memory path");
    TRY (VoteMemoryPath ());
    TRY (AllowDma ());
    if (mInstall) {
      return EFI_SUCCESS;                             /* modem stays in its boot ROM: no time limit */
    }
    TryImage ("--- correct file", Sbl, SblSize);
    MmioWrite32 (WDT + 0x04, 1);
    if (LinkIsUp () && ModemRead (BAR0 + 0x128) == 1) {
      Step ("MHI");
      TRY (StartMhi ());
      Step ("sending images");
      TRY (Sahara (Folder));
    }
  }
  if (!LinkIsUp () || (MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) == 0 || (MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) != 0) {
    Status = EFI_DEVICE_ERROR;
  }
Fail:
  return Status;
}

#ifdef UMI_MODEM_PROBE
#include "UmiProbe.inc"
#endif

STATIC VOID EFIAPI
OnReadyToBoot (IN EFI_EVENT Event, IN VOID *Context)
{
  EFI_STATUS            Status;
  EFI_PHYSICAL_ADDRESS  Sbl = 0;
  UINTN                 SblSize = 0;
  EFI_FILE_PROTOCOL     *Folder;

  if (mDone) {
    return;
  }
  mDone = TRUE;

  Report ("modem start version", 0x36);
  Watchdog (TRUE);
  Folder = OpenFirmwareFolder ();
  ShowPort (0);
  OpenEsp ();
  if (LastStartFailed ()) {
    Report ("the start before did not reach Windows: modem left off this time", 0);
    Watchdog (FALSE);
    PublishLog ();
    return;
  }
  mInstall = FileExists (L"\\umi-modem.install");
  if (!mInstall && !FileExists (L"\\umi-modem.on")) {
    /* Windows without the modem drivers resets about a minute after the start if the modem runs. */
    Report ("no umi-modem.on on the EFI partition: modem stays off", 0);
    Watchdog (FALSE);
    PublishLog ();
    return;
  }
  Report ("installation start (modem without firmware)", mInstall);
  SaveFile (L"\\umi-modem.run", "running", 7);
  Step ("start");
  Status = (Folder == NULL) ? EFI_NOT_FOUND : LoadFile (Folder, L"sbl1.mbn", &Sbl, &SblSize);
  Report ("sbl1.mbn", (UINT32)Status);
  Report ("sbl1.mbn size", (UINT32)SblSize);
  if (!EFI_ERROR (Status)) {
    UINT32  Crc = 0;
    gBS->CalculateCrc32 ((VOID *)(UINTN)Sbl, SblSize, &Crc);
    Report ("sbl1.mbn checksum (af6af20d = right)", Crc);
  }
  if (EFI_ERROR (Status)) {
    Sbl = 0;
  }
  MmioWrite32 (WDT + 0x04, 1);                        /* 15 seconds again */
  Report ("PCIe2 power domain before", MmioRead32 (GCC + 0x6004));
  Report ("phone status pin before", MmioRead32 (PIN (PIN_AP_STATUS) + 4));
  Update (PIN (PIN_MDM_STATUS), 0x3FF, 3U << 6);     /* inputs, no pull */
  Update (PIN (PIN_MDM_ERRFATAL), 0x3FF, 3U << 6);
  Pins ("modem status/error pins before");

  Status = EFI_DEVICE_ERROR;
  for (UINT32 Try = 1; Try <= 4 && EFI_ERROR (Status) && Sbl != 0; Try++) {        /* about one start in four fails inside the modem */
    Report ("---- try", Try);
#ifdef UMI_MODEM_PROBE
    mQuiet = TRUE;
#else
    mQuiet = Try > 1;                                                            /* later tries: only the result */
#endif
    Status = StartModem (Folder, Sbl, SblSize);
    mQuiet = FALSE;
    Report ("---- try ended", (UINT32)Status);
  }
  Report ("result", (UINT32)Status);
  if (!EFI_ERROR (Status) && LinkIsUp () && (mInstall || ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) != 0 &&
      (MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) == 0))) {
#ifdef UMI_MODEM_PROBE
    if (!mInstall) {
      Probe (Sbl, SblSize);
      PinOut (PIN_PERST, FALSE, 1);                   /* modem off, Windows does not see the port */
      Watchdog (FALSE);
      PrepareExit ();
      return;
    }
#endif
    HandOver ();
    ShowPort (1);
    SaveFile (L"\\umi-modem.run", NULL, 0);
    Step ("hand-over 3: finished, Windows next");
    Watchdog (FALSE);
    PrepareExit ();                                    /* the kept log stays: if Windows does not come up, the next start shows it */
    return;
  }
  Pins ("modem status/error pins after");
  if (LinkIsUp ()) {
    MmioWrite32 (CONF + 4, BIT1 | BIT10);             /* DMA off */
  }
  MicroSecondDelay (1000);
  PinOut (PIN_PERST, FALSE, 1);                       /* end of the test: modem back into reset */
  Watchdog (FALSE);
  MmioWrite32 (KEEP, 0);                              /* finished: nothing to show next time */
  SaveFile (L"\\umi-modem.run", NULL, 0);
  Step ("finished without hand-over");
  PublishLog ();
}

EFI_STATUS EFIAPI
UmiModemEntry (IN EFI_HANDLE ImageHandle, IN EFI_SYSTEM_TABLE *SystemTable)
{
  EFI_EVENT  Event;

  Report ("driver loaded", 1);
  PublishLog ();
  return EfiCreateEventReadyToBootEx (TPL_CALLBACK, OnReadyToBoot, NULL, &Event);
}
