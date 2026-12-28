/* SPDX-License-Identifier: BSD-2-Clause-Patent
   Smallest MHI host for the SBL stage of the SDX55: one command ring, two event rings, channel 2 (to the modem) and
   3 (from the modem), and the Sahara protocol on top. Layout: Linux drivers/bus/mhi/core. Rings live in the uncached,
   reserved RAM oops area: only aligned 32-bit accesses. */
#define RING_BASE    0xB0100000U
#define R_CHAN_CTX   (RING_BASE + 0x0000)
#define R_EVENT_CTX  (RING_BASE + 0x2000)
#define R_CMD_CTX    (RING_BASE + 0x3000)
#define R_CMD        (RING_BASE + 0x4000)
#define R_EVENT0     (RING_BASE + 0x5000)
#define R_EVENT1     (RING_BASE + 0x6000)
#define R_TX         (RING_BASE + 0x8000)
#define R_RX         (RING_BASE + 0x9000)
#define R_RX_BUF     (RING_BASE + 0x10000)
#define R_TX_BUF     (RING_BASE + 0x40000)
#define RING_BYTES   0x800U                 /* 128 entries of 16 bytes: command, tx, rx, both event rings */
#define RX_COUNT     32U
#define RX_SIZE      0x1000U
#define TX_PIECE     0x8000U
#define DATA_SIZE    0x200000U              /* one part of a file */

STATIC UINT32                mChTx = 2, mChRx = 3;
STATIC BOOLEAN               mDump32;
STATIC UINT32                mEventRead[2];
STATIC UINT32                mCmdNext, mTxNext, mRxNext;
STATIC UINT32                mTxDone, mCmdDone, mCmdCode;
STATIC UINT32                mRxFull[RX_COUNT], mRxHead, mRxTail;    /* finished packets: buffer number << 16 | length */
STATIC EFI_PHYSICAL_ADDRESS  mData;
#define EFS_TX  10U                         /* second channel pair: file system of the modem, kept by the phone */
#define EFS_RX  11U
STATIC UINT32                mEfsFull[RX_COUNT], mEfsHead, mEfsTail;

STATIC VOID
Put64 (IN UINT32 Address, IN UINT32 Value)
{
  MmioWrite32 (Address, Value);
  MmioWrite32 (Address + 4, 0);
}

STATIC VOID
Doorbell (IN UINT32 Register, IN UINT32 Value)
{
  MemoryFence ();
  MmioWrite32 (Register + 4, 0);
  MmioWrite32 (Register, Value);
  MemoryFence ();
}

STATIC VOID
RingContext (IN UINT32 Context, IN UINT32 A, IN UINT32 B, IN UINT32 C, IN UINT32 Ring, IN UINT32 Write)
{
  MmioWrite32 (Context, A);
  MmioWrite32 (Context + 4, B);
  MmioWrite32 (Context + 8, C);
  Put64 (Context + 12, Ring);
  Put64 (Context + 20, RING_BYTES);
  Put64 (Context + 28, Ring);
  Put64 (Context + 36, Write);
}

STATIC VOID
PutEntry (IN UINT32 Ring, IN UINT32 Index, IN UINT32 Pointer, IN UINT32 Word0, IN UINT32 Word1)
{
  UINT32  Entry = Ring + (Index % 128) * 16;

  Put64 (Entry, Pointer);
  MmioWrite32 (Entry + 8, Word0);
  MmioWrite32 (Entry + 12, Word1);
}

/* Takes all new events. */
STATIC VOID
Events (VOID)
{
  for (UINT32 i = 0; i < 2; i++) {
    UINT32  Ring    = (i == 0) ? R_EVENT0 : R_EVENT1;
    UINT32  Context = R_EVENT_CTX + 44 * i;

    while (mEventRead[i] != MmioRead32 (Context + 28)) {
      UINT32  Entry, Pointer, Word0, Word1, Type;

      if (MmioRead32 (Context + 28) < Ring || MmioRead32 (Context + 28) >= Ring + RING_BYTES) {
        return;
      }
      MemoryFence ();
      Entry   = mEventRead[i];
      Pointer = MmioRead32 (Entry);
      Word0   = MmioRead32 (Entry + 8);
      Word1   = MmioRead32 (Entry + 12);
      Type    = (Word1 >> 16) & 0xFF;
      if (Type == 0x21) {                               /* command finished */
        mCmdDone++;
        mCmdCode = Word0 >> 24;
      } else if (Type == 0x22) {                        /* transfer finished */
        if ((Word1 >> 24) == mChTx) {
          mTxDone = ((Pointer - R_TX) / 16) + 1;        /* entries up to here are done */
          if ((Word0 >> 24) != 2 && (Word0 >> 24) != 3) {
            Report ("  send event code", Word0);
          }
        } else if ((Word1 >> 24) == mChRx) {
          mRxFull[mRxHead++ % RX_COUNT] = (((Pointer - R_RX) / 16 % RX_COUNT) << 16) | (Word0 & 0xFFFF);
        } else if ((Word1 >> 24) == EFS_RX) {
          mEfsFull[mEfsHead++ % RX_COUNT] = (((Pointer - (RING_BASE + 0xB000)) / 16 % RX_COUNT) << 16) | (Word0 & 0xFFFF);
        }
      } else {
        Report ("  event", Word1);
        Report ("    data", Word0);
      }
      mEventRead[i] += 16;
      if (mEventRead[i] == Ring + RING_BYTES) {
        mEventRead[i] = Ring;
      }
      Put64 (Context + 36, (mEventRead[i] == Ring) ? Ring + RING_BYTES - 16 : mEventRead[i] - 16);
      Doorbell (BAR0 + MmioRead32 (BAR0 + 0x20) + 8 * i, MmioRead32 (Context + 36));
    }
  }
}

STATIC VOID
GiveBuffer (IN UINT32 Buffer)
{
  PutEntry (R_RX, mRxNext, R_RX_BUF + Buffer * RX_SIZE, RX_SIZE, (2U << 16) | BIT9 | BIT8);
  mRxNext++;
  Put64 (R_CHAN_CTX + 44 * mChRx + 36, R_RX + (mRxNext % 128) * 16);
}

STATIC EFI_STATUS
StartChannel (IN UINT32 Channel)
{
  UINT32  Before = mCmdDone;

  PutEntry (R_CMD, mCmdNext, 0, 0, (Channel << 24) | (18U << 16));
  mCmdNext++;
  Put64 (R_CMD_CTX + 36, R_CMD + (mCmdNext % 128) * 16);
  Doorbell (BAR0 + 0x70, R_CMD + (mCmdNext % 128) * 16);
  for (UINTN Ms = 0; Ms < 2000 && LinkIsUp (); Ms++) {
    Events ();
    if (mCmdDone != Before) {
      Report ("  channel started, code (1 = good)", (Channel << 16) | mCmdCode);
      return mCmdCode == 1 ? EFI_SUCCESS : EFI_DEVICE_ERROR;
    }
    MicroSecondDelay (1000);
  }
  Report ("  channel did not start", Channel);
  return EFI_TIMEOUT;
}

/* Sends memory in pieces and waits until the modem has taken everything. Length up to DATA_SIZE. */
STATIC EFI_STATUS
Send (IN UINT32 Address, IN UINT32 Length)
{
  UINT32  Last;

  while (Length != 0) {
    UINT32  Piece = MIN (Length, TX_PIECE);
    PutEntry (R_TX, mTxNext, Address, Piece, (2U << 16) | BIT9 | BIT8);
    mTxNext++;
    Address += Piece;
    Length  -= Piece;
  }
  Last    = (mTxNext - 1) % 128 + 1;
  mTxDone = 0;
  Put64 (R_CHAN_CTX + 44 * mChTx + 36, R_TX + (mTxNext % 128) * 16);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChTx, R_TX + (mTxNext % 128) * 16);
  for (UINTN Ticks = 0; Ticks < 50000 && LinkIsUp (); Ticks++) {
    Events ();
    if (mTxDone == Last) {
      return EFI_SUCCESS;
    }
    MicroSecondDelay (100);
  }
  Report ("  send: entries done", mTxDone);
  Report ("  send: entries wanted", Last);
  return EFI_TIMEOUT;
}

STATIC EFI_STATUS
SendWords (IN UINT32 Count, IN CONST UINT32 *Words)
{
  for (UINT32 i = 0; i < Count; i++) {
    MmioWrite32 (R_TX_BUF + 4 * i, Words[i]);
  }
  return Send (R_TX_BUF, 4 * Count);
}

STATIC EFI_STATUS
StartMhi (VOID)
{
  EFI_STATUS  Status;
  UINT32      Ms;

  for (UINT32 i = 0; i < 0x10000; i += 4) {
    MmioWrite32 (RING_BASE + i, 0);
  }
  RingContext (R_CHAN_CTX + 44 * mChTx, 1 | (2U << 8), 1, 1, R_TX, R_TX);          /* enabled, to the modem, event ring 1 */
  RingContext (R_CHAN_CTX + 44 * mChRx, 1 | (2U << 8), 2, 1, R_RX, R_RX);          /* enabled, from the modem */
  RingContext (R_EVENT_CTX, 0, 1, 1, R_EVENT0, R_EVENT0 + RING_BYTES - 16);
  RingContext (R_EVENT_CTX + 44, 0, 1, 2, R_EVENT1, R_EVENT1 + RING_BYTES - 16);
  RingContext (R_CMD_CTX, 0, 0, 0, R_CMD, R_CMD);
  mEventRead[0] = R_EVENT0;
  mEventRead[1] = R_EVENT1;
  MemoryFence ();

  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * 127, 0);
  Put64 (BAR0 + 0x58, R_CHAN_CTX);
  Put64 (BAR0 + 0x60, R_EVENT_CTX);
  Put64 (BAR0 + 0x68, R_CMD_CTX);
  MmioWrite32 (BAR0 + 0x10, (MmioRead32 (BAR0 + 0x10) & 0xFFFF) | (2U << 16));  /* two event rings, none in hardware */
  Put64 (BAR0 + 0x80, 0);
  Put64 (BAR0 + 0x98, 0);
  Put64 (BAR0 + 0x88, 0xFFFFFFFF);
  Put64 (BAR0 + 0xA0, 0xFFFFFFFF);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x20), R_EVENT0 + RING_BYTES - 16);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x20) + 8, R_EVENT1 + RING_BYTES - 16);
  MmioWrite32 (BAR0 + 0x38, 2U << 8);                                          /* working state M0 */
  for (Ms = 0; Ms < 2000 && LinkIsUp (); Ms++) {
    Events ();
    if (((MmioRead32 (BAR0 + 0x48) >> 8) & 0xFF) == 2) {
      break;
    }
    MicroSecondDelay (1000);
  }
  Report ("MHI status (2.. = working)", ModemRead (BAR0 + 0x48));
  TRY (StartChannel (mChTx));
  TRY (StartChannel (mChRx));
  for (UINT32 i = 0; i < RX_COUNT; i++) {
    GiveBuffer (i);
  }
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);
  return EFI_SUCCESS;
Fail:
  return Status;
}

/* Sahara image numbers, from Xiaomi's libmdmimgload.so. The partitions are only ever READ: this driver has no write
   call at all. mdm1m9kefs1..3 hold the calibration and the identity of the phone. */
STATIC CONST struct { UINT32 Id; CHAR16 *File; BOOLEAN Partition; } mFiles[] = {
  { 6,  L"apps.mbn" },            { 8,  L"qdsp6sw.mbn" },     { 21, L"sbl1.mbn" },    { 23, L"aop.mbn" },
  { 25, L"tz.mbn" },              { 29, L"acdb.mbn" },        { 33, L"hyp.mbn" },     { 36, L"multi_image_qti.mbn" },
  { 37, L"multi_image.mbn" },     { 38, L"xbl_cfg.elf" },     { 40, L"apdp.mbn" },    { 41, L"devcfg.mbn" },
  { 42, L"sec.elf" },
  { 34, L"mdmddr", TRUE },        { 16, L"mdm1m9kefs1", TRUE }, { 17, L"mdm1m9kefs2", TRUE },
  { 20, L"mdm1m9kefs3", TRUE },
};

STATIC EFI_DISK_IO_PROTOCOL   *mDisk;
STATIC EFI_BLOCK_IO_PROTOCOL  *mBlock;

STATIC EFI_STATUS
FindPartition (IN CONST CHAR16 *Name)
{
  EFI_HANDLE  *Handles;
  UINTN       Count;
  EFI_STATUS  Status;

  mDisk  = NULL;
  Status = gBS->LocateHandleBuffer (ByProtocol, &gEfiPartitionInfoProtocolGuid, NULL, &Count, &Handles);
  if (EFI_ERROR (Status)) {
    return Status;
  }
  for (UINTN i = 0; i < Count && mDisk == NULL; i++) {
    EFI_PARTITION_INFO_PROTOCOL  *Info;

    if (EFI_ERROR (gBS->HandleProtocol (Handles[i], &gEfiPartitionInfoProtocolGuid, (VOID **)&Info)) ||
        Info->Type != PARTITION_TYPE_GPT || StrnCmp (Info->Info.Gpt.PartitionName, Name, 36) != 0) {
      continue;
    }
    if (EFI_ERROR (gBS->HandleProtocol (Handles[i], &gEfiBlockIoProtocolGuid, (VOID **)&mBlock)) ||
        EFI_ERROR (gBS->HandleProtocol (Handles[i], &gEfiDiskIoProtocolGuid, (VOID **)&mDisk))) {
      mDisk = NULL;
    }
  }
  gBS->FreePool (Handles);
  return mDisk == NULL ? EFI_NOT_FOUND : EFI_SUCCESS;
}

STATIC EFI_STATUS
Sahara (IN EFI_FILE_PROTOCOL *Folder)
{
  EFI_FILE_PROTOCOL  *File   = NULL;
  UINT32             Current = MAX_UINT32, Total = 0;
  EFI_STATUS         Status  = EFI_SUCCESS;
  UINT32             Quiet   = 0;
  UINT32             Images  = 0;

  if (mData == 0) {
    mData = MAX_UINT32;
    TRY (gBS->AllocatePages (AllocateMaxAddress, EfiBootServicesData, EFI_SIZE_TO_PAGES (DATA_SIZE), &mData));
  }

  mDisk = NULL;
  while (Quiet < 10000 && LinkIsUp ()) {
    UINT32  Buffer, P[12], Slot;

    Events ();
    if (mRxHead == mRxTail) {
      MicroSecondDelay (1000);
      if (++Quiet % 1000 == 0) {
        MmioWrite32 (WDT + 0x04, 1);
      }
      continue;
    }
    Quiet = 0;
    MmioWrite32 (WDT + 0x04, 1);
    Slot   = mRxFull[mRxTail++ % RX_COUNT] >> 16;
    Buffer = R_RX_BUF + Slot * RX_SIZE;
    for (UINT32 i = 0; i < 12; i++) {
      P[i] = MmioRead32 (Buffer + 4 * i);
    }
    GiveBuffer (Slot);
    Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);

    if (P[0] == 1) {                                                           /* hello */
      UINT32  Answer[12] = { 2, 0x30, P[2], P[3], 0, P[5] };
      TRY (SendWords (12, Answer));
    } else if (P[0] == 3 || P[0] == 0x12) {                                    /* read: image, offset, size */
      UINT32  Id     = P[2];
      UINT32  Offset = (P[0] == 3) ? P[3] : P[4];
      UINT32  Length = (P[0] == 3) ? P[4] : P[6];

      if (Id != Current) {
        CHAR16   *Name = NULL;
        BOOLEAN  Partition = FALSE;

        Report ("Sahara: modem wants image", Id);
        for (UINTN i = 0; i < ARRAY_SIZE (mFiles); i++) {
          if (mFiles[i].Id == Id) {
            Name      = mFiles[i].File;
            Partition = mFiles[i].Partition;
          }
        }
        if (File != NULL) {
          File->Close (File);
          File = NULL;
        }
        mDisk = NULL;
        if (Name == NULL) {
          Report ("  no file for this number: stop", Id);
          Status = EFI_UNSUPPORTED;
          goto Fail;
        }
        if (Partition) {
          TRY (FindPartition (Name));
        } else {
          TRY (Folder->Open (Folder, &File, Name, EFI_FILE_MODE_READ, 0));
        }
        Current = Id;
        Total   = 0;
      }
      if (mDisk == NULL) {
        TRY (File->SetPosition (File, Offset));
      }
      while (Length != 0) {
        UINTN  Part = MIN (Length, DATA_SIZE);
        MmioWrite32 (WDT + 0x04, 1);
        if (mDisk != NULL) {
          TRY (mDisk->ReadDisk (mDisk, mBlock->Media->MediaId, Offset, Part, (VOID *)(UINTN)mData));
          Offset += (UINT32)Part;
        } else {
          TRY (File->Read (File, &Part, (VOID *)(UINTN)mData));
        }
        if (Part == 0) {
          Report ("  read past the end of the file", Offset);
          Status = EFI_END_OF_FILE;
          goto Fail;
        }
        WriteBackInvalidateDataCacheRange ((VOID *)(UINTN)mData, Part);
        TRY (Send ((UINT32)mData, (UINT32)Part));
        Length -= (UINT32)Part;
        Total  += (UINT32)Part;
      }
    } else if (P[0] == 4) {                                                    /* end of image */
      UINT32  Done[2] = { 5, 8 };
      Images++;
      Report ("Sahara: end of image", P[2]);
      Report ("  status (0 = good)", P[3]);
      Report ("  bytes sent", Total);
      if (P[3] != 0) {
        Status = EFI_DEVICE_ERROR;
        goto Fail;
      }
      Current = MAX_UINT32;
      TRY (SendWords (2, Done));
    } else if (P[0] == 6) {                                                    /* 0 = more to come, 1 = that was all */
      if (P[2] == 1) {
        /* Reset MHI now, while the boot loader still owns it. The modem system then waits for a host that sets M0: Windows.
           Later is too late: a reset (ours, or the one MhiHost.sys does when it finds M0) crashes the running modem system. */
        MicroSecondDelay (5000);
        if (LinkIsUp ()) {
          MmioWrite32 (BAR0 + 0x38, BIT1);
          MemoryFence ();
        }
        Report ("Sahara: ALL IMAGES SENT", Images);
        break;
      }
    } else {
      Report ("Sahara: packet", P[0]);
      Report ("  word 1", P[1]);
      Report ("  word 2", P[2]);
    }
  }
  /* The modem system starts. Only changes are shown: error pin 4, status pin 0 | link state | boot stage | MHI state, control */
  for (UINT32 Ms = 0, Before = 0, Lines = 0; Ms < 700; Ms++) {
    UINT32  Now = ((MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) << 24) | ((MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) << 28) |
                  (LinkIsUp () ? 0x110000 : 0);

    if (Now & 0x110000) {
      Now |= (ModemRead (BAR0 + 0x128) & 0xF) << 12;
      Now |= (ModemRead (BAR0 + 0x48) & 0xF00) | ((ModemRead (BAR0 + 0x48) & 0xF) << 4) | (ModemRead (BAR0 + 0x38) & 0xF);
    }
    if (Now != Before && Lines++ < 40) {
      Report ("start: pins/link/stage.state.ready.reset", Now);
      Report ("  after ms", Ms);
      Before = Now;
    }
    if (Ms % 1000 == 0) {
      MmioWrite32 (WDT + 0x04, 1);
    }
    MicroSecondDelay (1000);
  }
Fail:
  if (File != NULL) {
    File->Close (File);
  }
  Report ("Sahara result", (UINT32)Status);
  Report ("  boot stage", ModemRead (BAR0 + 0x128));
  Report ("  MHI status", ModemRead (BAR0 + 0x48));
  return Status;
}
