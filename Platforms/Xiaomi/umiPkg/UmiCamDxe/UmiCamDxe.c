/** @file
  Xiaomi Mi 10 (umi), camera bring-up step 1: switches on the camera block's bus clocks, its top power switch and a few
  basic clocks. Then, for capture: camera PLL0 (1200 MHz) feeding the receiver, raw-capture and bus clocks. The camera's
  memory-access (SMMU) entry is made by UmiBusDxe. Every step is checked before the next one
  touches anything that depends on it; on the first failure nothing further is written.

  Offsets: Linux gcc-kona.c, camcc-kona.c and the Mi 10 device tree (titan_top_gdsc).

  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#include <Uefi.h>
#include <Library/ArmLib.h>
#include <Library/IoLib.h>
#include <Library/TimerLib.h>
#include <Library/UefiBootServicesTableLib.h>

#define GCC               0x00100000U
#define CAMCC             0x0AD00000U
#define CBCR_ENABLE       BIT0
#define CBCR_OFF          BIT31
#define TITAN_TOP_GDSCR   (CAMCC + 0xC144U)
#define   GDSC_COLLAPSE   BIT0
#define   GDSC_HW_CTRL    BIT1
#define   GDSC_PWR_ON     BIT31

STATIC EFI_EVENT  mExitEvent;

/* every branch clock of Linux camcc-kona.c (made from it): offset in CAMCC */
STATIC CONST UINT32  mBranches[] = {
  0x05018,  /* cam_cc_mclk0_clk */
  0x05034,  /* cam_cc_mclk1_clk */
  0x05050,  /* cam_cc_mclk2_clk */
  0x0506C,  /* cam_cc_mclk3_clk */
  0x05088,  /* cam_cc_mclk4_clk */
  0x050A4,  /* cam_cc_mclk5_clk */
  0x050C0,  /* cam_cc_mclk6_clk */
  0x06018,  /* cam_cc_csi0phytimer_clk */
  0x0601C,  /* cam_cc_csiphy0_clk */
  0x06038,  /* cam_cc_csi1phytimer_clk */
  0x0603C,  /* cam_cc_csiphy1_clk */
  0x06058,  /* cam_cc_csi2phytimer_clk */
  0x0605C,  /* cam_cc_csiphy2_clk */
  0x06078,  /* cam_cc_csi3phytimer_clk */
  0x0607C,  /* cam_cc_csiphy3_clk */
  0x06098,  /* cam_cc_csi4phytimer_clk */
  0x0609C,  /* cam_cc_csiphy4_clk */
  0x060B8,  /* cam_cc_csi5phytimer_clk */
  0x060BC,  /* cam_cc_csiphy5_clk */
  0x0C018,  /* cam_cc_ife_lite_clk */
  0x0C034,  /* cam_cc_ife_lite_csid_clk */
  0x0C03C,  /* cam_cc_ife_lite_cphy_rx_clk */
  0x0C040,  /* cam_cc_ife_lite_ahb_clk */
  0x0C044,  /* cam_cc_ife_lite_axi_clk */
  0x0C0D4,  /* cam_cc_cci_0_clk */
  0x0C0F0,  /* cam_cc_cci_1_clk */
  0x0C0F4,  /* cam_cc_cpas_ahb_clk */
  0x0C114,  /* cam_cc_camnoc_axi_clk */
  0x0C11C,  /* cam_cc_camnoc_dcd_xo_clk */
  0x0C150,  /* cam_cc_core_ahb_clk */
  0x0C16C,  /* cam_cc_gdsc_clk */
  0x0C188,  /* cam_cc_sleep_clk */
};


STATIC BOOLEAN
Branch (IN UINTN Cbcr)
{
  UINTN  Us;

  MmioOr32 (Cbcr, CBCR_ENABLE);
  ArmDataSynchronizationBarrier ();
  for (Us = 0; Us < 200; Us++) {
    if (!(MmioRead32 (Cbcr) & CBCR_OFF)) {
      return TRUE;
    }
    MicroSecondDelay (1);
  }
  return FALSE;
}

/* Power switch of one camera section: on, and wait until it says so. */
STATIC BOOLEAN
Gdsc (IN UINTN Gdscr)
{
  UINTN  Us;

  MmioAnd32 (Gdscr, ~(UINT32)(GDSC_COLLAPSE | GDSC_HW_CTRL));
  ArmDataSynchronizationBarrier ();
  for (Us = 0; !(MmioRead32 (Gdscr) & GDSC_PWR_ON); Us++) {
    if (Us >= 1000) {
      return FALSE;
    }
    MicroSecondDelay (1);
  }
  MicroSecondDelay (5);
  return TRUE;
}

/* Camera PLL0 (Lucid): 19.2 MHz * 62.5 = 1200 MHz; "even" output 600, "odd" output 400. Values and order: camcc-kona.c and
   clk-alpha-pll.c (clk_lucid_pll_configure, alpha_pll_lucid_enable). It calibrates when it first leaves reset. */
#define PLL0_MODE      (CAMCC + 0x00U)
#define   PLL_OUTCTRL    BIT0
#define   PLL_RESET_N    BIT2
#define   PLL_BYPASS_UPD BIT23
#define   PLL_LOCKED     BIT31

STATIC BOOLEAN
Pll0On (VOID)
{
  UINTN  Us;

  if ((MmioRead32 (PLL0_MODE) & (PLL_LOCKED | PLL_OUTCTRL)) == (PLL_LOCKED | PLL_OUTCTRL)) {
    return TRUE;
  }
  MmioWrite32 (CAMCC + 0x04, 0x3E);        /* L */
  MmioWrite32 (CAMCC + 0x08, 0x44);        /* calibration L */
  MmioWrite32 (CAMCC + 0x40, 0x8000);      /* alpha: .5 */
  MmioWrite32 (CAMCC + 0x18, 0x20485699);  /* config */
  MmioWrite32 (CAMCC + 0x1C, 0x00002261);
  MmioWrite32 (CAMCC + 0x20, 0x329A699C);
  MmioWrite32 (CAMCC + 0x0C, 0x00003100);  /* user: even = /2, odd = /3 */
  MmioWrite32 (CAMCC + 0x10, 0x00000805);
  MmioOr32 (PLL0_MODE, PLL_BYPASS_UPD);
  MmioAnd32 (PLL0_MODE, ~(UINT32)PLL_OUTCTRL);
  MmioWrite32 (CAMCC + 0x38, 0);           /* standby */
  ArmDataSynchronizationBarrier ();
  MmioOr32 (PLL0_MODE, PLL_RESET_N);
  ArmDataSynchronizationBarrier ();
  MicroSecondDelay (10);
  MmioWrite32 (CAMCC + 0x38, 1);           /* run */
  ArmDataSynchronizationBarrier ();
  for (Us = 0; !(MmioRead32 (PLL0_MODE) & PLL_LOCKED); Us++) {
    if (Us >= 1500) {
      MmioWrite32 (CAMCC + 0x38, 0);
      return FALSE;
    }
    MicroSecondDelay (1);
  }
  MmioOr32 (CAMCC + 0x0C, 0x7);            /* main, even, odd outputs */
  MmioOr32 (PLL0_MODE, PLL_OUTCTRL);
  ArmDataSynchronizationBarrier ();
  return TRUE;
}

/* Clock source: register value = source in bits 10:8 (2 = PLL0 even, 3 = PLL0 odd), divider as 2 * div - 1 */
STATIC VOID
Source (IN UINT32 Cmd, IN UINT32 Cfg)
{
  UINTN  Us;

  MmioWrite32 (CAMCC + Cmd + 4, Cfg);
  ArmDataSynchronizationBarrier ();
  MmioOr32 (CAMCC + Cmd, BIT0);
  for (Us = 0; (MmioRead32 (CAMCC + Cmd) & BIT0) && Us < 500; Us++) {
    MicroSecondDelay (1);
  }
}

STATIC VOID
CameraOn (VOID)
{
  UINTN  Index;

  if (!Branch (GCC + 0xB008) || !Branch (GCC + 0xB040)) {   /* gcc_camera_ahb_clk, gcc_camera_xo_clk */
    return;
  }
  Branch (GCC + 0xB02C);                                    /* gcc_camera_hf_axi_clk */
  Branch (GCC + 0xB030);                                    /* gcc_camera_sf_axi_clk */

  if (!Gdsc (TITAN_TOP_GDSCR) || !Branch (CAMCC + 0xC150)) {   /* cam_cc_core_ahb_clk */
    return;
  }
  /* Only what qccamavs8250 uses (sensor clocks, control bus, receivers, the lite image front end): everything else of
     the camera block stays off. */
  for (Index = 0; Index < ARRAY_SIZE (mBranches); Index++) {
    Branch (CAMCC + mBranches[Index]);
  }

  if (Pll0On ()) {          /* only then: a clock switched to a dead source would stop */
    Source (0x0A068, 0x301);   /* cphy_rx 400 MHz */
    Source (0x06040, 0x203);   /* csi2phytimer 300 MHz */
    Source (0x0C000, 0x301);   /* ife_lite 400 MHz */
    Source (0x0C01C, 0x301);   /* ife_lite_csid 400 MHz */
    Source (0x0C0F8, 0x301);   /* camnoc_axi 400 MHz */
  }
}

STATIC VOID EFIAPI
OnExitBootServices (IN EFI_EVENT Event, IN VOID *Context)
{
  CameraOn ();   /* again: other firmware drivers may have switched clocks off */
}

EFI_STATUS EFIAPI
UmiCamEntry (IN EFI_HANDLE ImageHandle, IN EFI_SYSTEM_TABLE *SystemTable)
{
  CameraOn ();
  return gBS->CreateEvent (EVT_SIGNAL_EXIT_BOOT_SERVICES, TPL_CALLBACK, OnExitBootServices, NULL, &mExitEvent);
}
