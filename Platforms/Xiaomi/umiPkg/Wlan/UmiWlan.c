/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <Uefi.h>
#include <Library/BaseLib.h>
#include <Library/DebugLib.h>
#include <Library/DevicePathLib.h>
#include <Library/IoLib.h>
#include <Library/PrintLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>
#include <Protocol/LoadedImage.h>
#include <Protocol/SimpleFileSystem.h>
#include "umi_pcie.h"
#include "umi_pcie_status.h"
#include "UmiWlanRpmh.inc"

static uint32_t ReadRegister(void *Context, uint32_t Address)
{
  (VOID)Context;
  return MmioRead32(Address);
}

static void WriteRegister(void *Context, uint32_t Address, uint32_t Value)
{
  (VOID)Context;
  MmioWrite32(Address, Value);
  MemoryFence();
}

static void Delay(void *Context, unsigned Microseconds)
{
  (VOID)Context;
  MicroSecondDelay(Microseconds);
}

static void Report(void *Context, const char *Label, uint32_t Value)
{
  EFI_FILE_PROTOCOL *Log = Context;
  CHAR8 Text[128];
  UINTN Length;
  if (Log == NULL) return;
  Length = AsciiSPrint(Text, sizeof(Text), "%a: %08x\r\n", Label, Value);
  Log->Write(Log, &Length, Text);
  Log->Flush(Log);
}

static int PowerOn(void *Context)
{
  EFI_STATUS Status = EnableWlanRails();
  if (EFI_ERROR(Status)) Report(Context, "RPMh rail index (zero based)", (UINT32)mWlanRailIndex);
  Report(Context, "RPMh status", (UINT32)Status);
  return EFI_ERROR(Status) ? EIO : 0;
}

static EFI_HANDLE FindWindowsEsp(VOID)
{
  EFI_HANDLE *Handles;
  EFI_HANDLE Esp = NULL;
  UINTN Count;
  EFI_STATUS Status = gBS->LocateHandleBuffer(ByProtocol,
    &gEfiSimpleFileSystemProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR(Status)) return NULL;

  for (UINTN Index = 0; Index < Count; Index++) {
    EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *FileSystem;
    EFI_FILE_PROTOCOL *Root, *Tag;

    Status = gBS->HandleProtocol(Handles[Index],
      &gEfiSimpleFileSystemProtocolGuid, (VOID **)&FileSystem);
    if (EFI_ERROR(Status) || EFI_ERROR(FileSystem->OpenVolume(FileSystem, &Root)))
      continue;

    Status = Root->Open(Root, &Tag, L"\\UMI_ESP_TARGET.TAG", EFI_FILE_MODE_READ, 0);
    Root->Close(Root);
    if (EFI_ERROR(Status)) continue;

    Tag->Close(Tag);
    Esp = Handles[Index];
    break;
  }

  gBS->FreePool(Handles);
  return Esp;
}

EFI_STATUS EFIAPI UmiWlanMain(EFI_HANDLE Image, EFI_SYSTEM_TABLE *SystemTable)
{
  EFI_LOADED_IMAGE_PROTOCOL *Loaded;
  EFI_SIMPLE_FILE_SYSTEM_PROTOCOL *FileSystem;
  EFI_FILE_PROTOCOL *Root, *Log, *Marker;
  BOOLEAN LeaveLinkUp, BootWindows;
  EFI_STATUS Status;
  EFI_HANDLE Next = NULL;
  EFI_DEVICE_PATH_PROTOCOL *Path;
  struct umi_pcie Host = {0};
  struct umi_pcie_io Io = { NULL, ReadRegister, WriteRegister, PowerOn, Delay, Report };

  (VOID)SystemTable;
  Status = gBS->HandleProtocol(Image, &gEfiLoadedImageProtocolGuid, (VOID **)&Loaded);
  if (EFI_ERROR(Status)) return Status;
  Status = gBS->HandleProtocol(Loaded->DeviceHandle, &gEfiSimpleFileSystemProtocolGuid,
                               (VOID **)&FileSystem);
  if (EFI_ERROR(Status)) return Status;
  Status = FileSystem->OpenVolume(FileSystem, &Root);
  if (EFI_ERROR(Status)) return Status;
  LeaveLinkUp = !EFI_ERROR(Root->Open(Root, &Marker, L"\\umi-wlan-enumerate",
                                     EFI_FILE_MODE_READ, 0));
  if (LeaveLinkUp) Marker->Close(Marker);
  BootWindows = !EFI_ERROR(Root->Open(Root, &Marker, L"\\umi-wlan-win11",
                                      EFI_FILE_MODE_READ, 0));
  if (BootWindows) Marker->Close(Marker);
  Status = Root->Open(Root, &Log, L"\\umi-wlan-uefi.log",
                      EFI_FILE_MODE_CREATE | EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0);
  Root->Close(Root);
  if (EFI_ERROR(Status)) return Status;
  Io.context = Log;
  Report(Log, "PCIe0 probe start", 1);
  int Result = umi_pcie_enumerate(&Host, &Io);
  Report(Log, "PCIe0 probe result", (UINT32)Result);
  /* The enumeration probe owns no Windows IOMMU/MSI configuration. */
  if (Result == 0) {
    Result = umi_pcie_prepare_stream(&Host);
    Report(Log, "PCIe0 stream setup result", (UINT32)Result);
    if (Result != 0 || !LeaveLinkUp) umi_pcie_quiesce(&Host);
    else Report(Log, "Leaving PCIe link up with bus mastering off", 1);
  }
  /* Switch MDSS APPS_SMMU SIDs (0x0820 mask 0x0402) to a dedicated M=0 identity bypass CB
   * in UEFI (where 0x15000000 is mapped and unlocked) so Adreno650.sys can perform
   * zero-copy DPU 6.0 hardware scanout from any <4GB contiguous primary BO. */
  {
    const UINT32 Smmu = 0x15000000U;
    UINT32 idr0 = MmioRead32(Smmu + 0x020U);
    UINT32 idr1 = MmioRead32(Smmu + 0x024U);
    UINT32 numSmr = idr0 & 0xFFU;
    UINT32 numCb  = idr1 & 0xFFU;
    UINT32 pgSz   = (idr1 >> 31) ? 0x10000U : 0x1000U;
    UINT32 numPg  = 2U << ((idr1 >> 28) & 7U);
    BOOLEAN usedCb[128] = { FALSE };
    UINT32 mdssSlots[8];
    UINT32 mdssCnt = 0U;
    for (UINT32 n = 0; n < numSmr && n < 128U; n++) {
      UINT32 smr  = MmioRead32(Smmu + 0x800U + 4U * n);
      UINT32 s2cr = MmioRead32(Smmu + 0xC00U + 4U * n);
      if (smr & BIT31) {
        UINT32 cb = s2cr & 0xFFU;
        if (((s2cr >> 16) & 3U) == 0U && cb < 128U) usedCb[cb] = TRUE;
        UINT32 id = smr & 0x7FFFU;
        UINT32 msk = (smr >> 16) & 0x7FFFU;
        if (((id ^ 0x0820U) & ~(msk | 0x0402U)) == 0U || ((id ^ 0x0C20U) & ~(msk | 0x0002U)) == 0U) {
          Report(Log, "MDSS SMR idx", n);
          Report(Log, "MDSS SMR val", smr);
          Report(Log, "MDSS S2CR val", s2cr);
          if (mdssCnt < 8U) mdssSlots[mdssCnt++] = n;
        }
      }
    }
    UINT32 freeCb = 0xFFFFFFFFU;
    for (UINT32 cb = 0; cb < numCb && cb < 128U; cb++) {
      UINT32 cbOff = (numPg + cb) * pgSz;
      if (cbOff + 0x1000U > 0x000D0000U) break;
      if (!usedCb[cb] && (MmioRead32(Smmu + cbOff) & 1U) == 0U) {
        freeCb = cb;
        break;
      }
    }
    if (mdssCnt > 0U && freeCb != 0xFFFFFFFFU) {
      UINT32 cbOff = (numPg + freeCb) * pgSz;
      MmioWrite32(Smmu + cbOff, 0U);                         /* SCTLR: M=0 identity bypass */
      MmioWrite32(Smmu + pgSz + 0x800U + 4U * freeCb, 1U);   /* CBA2R: VA64 */
      MmioWrite32(Smmu + pgSz + 4U * freeCb, 0x0F210000U);   /* CBAR: S1+S2 bypass */
      MemoryFence();
      for (UINT32 k = 0; k < mdssCnt; k++) {
        MmioWrite32(Smmu + 0xC00U + 4U * mdssSlots[k], freeCb);
      }
      MemoryFence();
      MmioWrite32(Smmu + 0x07CU, 0U); /* TLBIALLNSNH */
      MmioWrite32(Smmu + 0x070U, 0U); /* TLBGSYNC */
      for (UINT32 t = 0; t < 100000U; t++) {
        if ((MmioRead32(Smmu + 0x074U) & 1U) == 0U) break;
      }
      Report(Log, "MDSS bypass CB installed", freeCb);
      Report(Log, "MDSS bypass SGFSR", MmioRead32(Smmu + 0x048U));
    }
  }
  /* Power on FTS521 touchscreen AVDD (TLMM SOUTH GPIO 69), release reset (GPIO 38),
   * and send I2C SENSE_ON (0xA0 0x00 0x01 @ 0x49) via bit-banged GPIO 36(SDA)/37(SCL)
   * so umi-touch.sys receives touch events immediately on every boot. */
  {
    const UINT32 TlmmSouth = 0x0F500000U;
    const UINT32 GpioSda   = TlmmSouth + 36U * 0x1000U;
    const UINT32 GpioScl   = TlmmSouth + 37U * 0x1000U;
    const UINT32 GpioRst   = TlmmSouth + 38U * 0x1000U;
    const UINT32 GpioAvdd  = TlmmSouth + 69U * 0x1000U;
    const UINT8  SenseOn[4] = { (0x49U << 1) | 0U, 0xA0U, 0x00U, 0x01U };

    /* GPIO 69 (AVDD 3.3V): output HIGH, func=0, 2mA */
    MmioWrite32(GpioAvdd + 4U, BIT1);
    MmioWrite32(GpioAvdd + 0U, BIT9);
    MemoryFence();
    MicroSecondDelay(10000);
    /* GPIO 38 (fts_rst): pull LOW 10ms, then HIGH */
    MmioWrite32(GpioRst + 4U, 0U);
    MmioWrite32(GpioRst + 0U, BIT9);
    MemoryFence();
    MicroSecondDelay(10000);
    MmioWrite32(GpioRst + 4U, BIT1);
    MemoryFence();
    MicroSecondDelay(50000); /* 50ms for FTS521 FW boot */

    /* Open-drain bitbang I2C on GPIO 36 (SDA) / GPIO 37 (SCL): input+pullup = HIGH, output 0 = LOW */
    #define BB_SDA_HI() do { MmioWrite32(GpioSda + 0U, 0x3U); MemoryFence(); } while (0)
    #define BB_SDA_LO() do { MmioWrite32(GpioSda + 4U, 0U); MmioWrite32(GpioSda + 0U, BIT9); MemoryFence(); } while (0)
    #define BB_SCL_HI() do { MmioWrite32(GpioScl + 0U, 0x3U); MemoryFence(); } while (0)
    #define BB_SCL_LO() do { MmioWrite32(GpioScl + 4U, 0U); MmioWrite32(GpioScl + 0U, BIT9); MemoryFence(); } while (0)

    BB_SDA_HI(); BB_SCL_HI(); MicroSecondDelay(20);
    /* START */
    BB_SDA_LO(); MicroSecondDelay(10); BB_SCL_LO(); MicroSecondDelay(10);
    UINT32 ackMask = 0;
    for (UINTN b = 0; b < 4; b++) {
      UINT8 byte = SenseOn[b];
      for (INTN bit = 7; bit >= 0; bit--) {
        if (byte & (1U << bit)) BB_SDA_HI(); else BB_SDA_LO();
        MicroSecondDelay(5);
        BB_SCL_HI(); MicroSecondDelay(10);
        BB_SCL_LO(); MicroSecondDelay(5);
      }
      BB_SDA_HI(); MicroSecondDelay(5);
      BB_SCL_HI(); MicroSecondDelay(10);
      UINT32 sdaIn = MmioRead32(GpioSda + 4U) & 1U;
      if (sdaIn == 0U) ackMask |= (1U << b);
      BB_SCL_LO(); MicroSecondDelay(5);
    }
    /* STOP */
    BB_SDA_LO(); MicroSecondDelay(10);
    BB_SCL_HI(); MicroSecondDelay(10);
    BB_SDA_HI(); MicroSecondDelay(10);
    #undef BB_SDA_HI
    #undef BB_SDA_LO
    #undef BB_SCL_HI
    #undef BB_SCL_LO
    Report(Log, "Touch SENSE_ON ackMask (expect 0xF)", ackMask);
  }
  Log->Close(Log);

  EFI_HANDLE Target = BootWindows ? FindWindowsEsp() : Loaded->DeviceHandle;
  if (Target == NULL) return EFI_NOT_FOUND;
  Path = FileDevicePath(Target, BootWindows ? L"\\EFI\\BOOT\\bootaa64.efi"
                                            : L"\\EFI\\BOOT\\bootaa64.winpe");
  if (Path == NULL) return EFI_OUT_OF_RESOURCES;
  Status = gBS->LoadImage(FALSE, Image, Path, NULL, 0, &Next);
  return EFI_ERROR(Status) ? Status : gBS->StartImage(Next, NULL, NULL);
}
