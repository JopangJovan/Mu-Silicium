/* SPDX-License-Identifier: BSD-2-Clause-Patent
   Test only (UMI_MODEM_PROBE): talks to the running modem system over IPC router (channels 20/21) without Windows, waits for
   its crash, then lets its boot loader hand out the crash memory (Sahara memory debug) and saves it on the EFI partition.
   The files stay on the phone; they can hold private data. */
#define PROBE_PORT  0x4000U

STATIC UINT32  mSvc[3][3];                  /* service, node, port of DMS and LOC */

/* ---- file system of the modem: the modem hands it over now and then (Sahara memory debug, as `ks` in Android answers it).
   The data is taken and thrown away: the partitions of the phone stay as they are. ---- */
#define E_TX      (RING_BASE + 0xA000)
#define E_RX      (RING_BASE + 0xB000)
#define E_TX_BUF  (RING_BASE + 0x50000)
#define E_RX_BUF  (RING_BASE + 0x60000)
#define E_PIECE   0x4000U

STATIC UINT32  mETx, mERx, mEWant, mEGot, mEntry, mEntries, mEOffset, mESyncs;
STATIC UINT8   mETable[64 * 8];
STATIC BOOLEAN mETableRead, mE32;

STATIC VOID
EfsGive (IN UINT32 Buffer)
{
  PutEntry (E_RX, mERx, E_RX_BUF + Buffer * RX_SIZE, RX_SIZE, (2U << 16) | BIT9 | BIT8);
  mERx++;
  Put64 (R_CHAN_CTX + 44 * EFS_RX + 36, E_RX + (mERx % 128) * 16);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * EFS_RX, E_RX + (mERx % 128) * 16);
}

STATIC VOID
EfsSend (IN UINT32 Count, IN CONST UINT32 *Words)
{
  UINT32  B = E_TX_BUF + 64 * (mETx % 128);

  for (UINT32 i = 0; i < Count; i++) {
    MmioWrite32 (B + 4 * i, Words[i]);
  }
  PutEntry (E_TX, mETx, B, 4 * Count, (2U << 16) | BIT9 | BIT8);
  mETx++;
  Put64 (R_CHAN_CTX + 44 * EFS_TX + 36, E_TX + (mETx % 128) * 16);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * EFS_TX, E_TX + (mETx % 128) * 16);
}

STATIC VOID
EfsRead (IN UINT32 Address, IN UINT32 Length)
{
  UINT32  A[4] = { 0x0A, 16, Address, Length };
  UINT32  B[6] = { 0x11, 24, Address, 0, Length, 0 };

  mEWant = Length;
  mEGot  = 0;
  if (mE32) {
    EfsSend (4, A);
  } else {
    EfsSend (6, B);
  }
}

STATIC VOID
EfsNext (VOID)
{
  UINT32  *T, Address, Length;

  while (mEntry < mEntries) {
    T       = (UINT32 *)(mETable + mEntry * (mE32 ? 52 : 64));
    Address = mE32 ? T[1] : T[2];
    Length  = mE32 ? T[2] : T[4];
    if (mEOffset == 0) {
      Report ("  EFS part", mEntry);
      Report ("    bytes", Length);
    }
    if (mEOffset < Length) {
      UINT32  Piece = MIN (E_PIECE, Length - mEOffset);
      EfsRead (Address + mEOffset, Piece);
      mEOffset += Piece;
      return;
    }
    mEOffset = 0;
    mEntry++;
  }
  {
    UINT32  Reset[2] = { 7, 8 };
    EfsSend (2, Reset);
  }
}

STATIC VOID
EfsServe (VOID)
{
  while (mEfsHead != mEfsTail) {
    UINT32  Entry = mEfsFull[mEfsTail++ % RX_COUNT], Slot = Entry >> 16, Bytes = Entry & 0xFFFF, P[8];

    for (UINT32 i = 0; i < 8; i++) {
      P[i] = MmioRead32 (E_RX_BUF + Slot * RX_SIZE + 4 * i);
    }
    if (mEWant != 0) {                                  /* raw data */
      if (!mETableRead) {
        for (UINT32 i = 0; i < Bytes && mEGot + i < sizeof (mETable); i += 4) {
          *(UINT32 *)(mETable + mEGot + i) = MmioRead32 (E_RX_BUF + Slot * RX_SIZE + i);
        }
      }
      mEGot += Bytes;
      EfsGive (Slot);
      if (mEGot >= mEWant) {
        if (!mETableRead) {
          mETableRead = TRUE;
          mEntries    = MIN (mEWant, (UINT32)sizeof (mETable)) / (mE32 ? 52 : 64);
          mEntry      = mEOffset = 0;
        }
        mEWant = 0;
        EfsNext ();
      }
      continue;
    }
    EfsGive (Slot);
    if (P[0] == 1) {
      UINT32  Answer[12] = { 2, 0x30, P[2], P[3], 0, P[5] };
      Report ("  EFS: modem wants to save, mode", P[5]);
      Report ("    at ms", (UINT32)(GetPerformanceCounter () / 19200));
      EfsSend (12, Answer);
    } else if (P[0] == 9 || P[0] == 0x10) {
      mE32        = (P[0] == 9);
      mETableRead = FALSE;
      EfsRead (P[2], MIN (mE32 ? P[3] : P[4], (UINT32)sizeof (mETable)));
    } else if (P[0] == 8) {
      mESyncs++;
      Report ("  EFS: saved, count", mESyncs);
      Report ("    at ms", (UINT32)(GetPerformanceCounter () / 19200));
    } else {
      Report ("  EFS: packet", P[0]);
      Report ("    word 2", P[2]);
      Report ("    word 3", P[3]);
    }
  }
}

STATIC EFI_STATUS
EfsStart (VOID)
{
  EFI_STATUS  Status;

  mETx = mERx = mEWant = 0;
  mEfsHead = mEfsTail = 0;
  RingContext (R_CHAN_CTX + 44 * EFS_TX, 1 | (2U << 8), 1, 1, E_TX, E_TX);
  RingContext (R_CHAN_CTX + 44 * EFS_RX, 1 | (2U << 8), 2, 1, E_RX, E_RX);
  MemoryFence ();
  TRY (StartChannel (EFS_TX));
  TRY (StartChannel (EFS_RX));
  for (UINT32 i = 0; i < RX_COUNT; i++) {
    EfsGive (i);
  }
Fail:
  return Status;
}

STATIC UINT32
Now (VOID)
{
  return (UINT32)(GetPerformanceCounter () / 19200);
}

STATIC BOOLEAN
ErrFatal (VOID)
{
  return (MmioRead32 (PIN (PIN_MDM_ERRFATAL) + 4) & 1) != 0;
}

STATIC EFI_STATUS
SendPacket (IN UINT32 Type, IN UINT32 SrcPort, IN UINT32 Node, IN UINT32 Port, IN UINT32 Bytes, IN UINT32 Words, IN CONST UINT32 *Data)
{
  UINT32  P[16] = { 1, Type, 1, SrcPort, 0, Bytes, Node, Port };

  for (UINT32 i = 0; i < Words; i++) {
    P[8 + i] = Data[i];
  }
  return SendWords (8 + Words, P);
}

/* Takes one packet if there is one. */
STATIC BOOLEAN
TakePacket (OUT UINT32 *Type)
{
  UINT32  Slot, B, W, Src, SrcPort, DstPort, Confirm, D;

  Events ();
  EfsServe ();
  if (mRxHead == mRxTail) {
    return FALSE;
  }
  Slot = mRxFull[mRxTail++ % RX_COUNT] >> 16;
  B    = R_RX_BUF + Slot * RX_SIZE;
  W    = MmioRead32 (B);
  if (W == 1) {
    *Type = MmioRead32 (B + 4); Src = MmioRead32 (B + 8); SrcPort = MmioRead32 (B + 12); Confirm = MmioRead32 (B + 16); DstPort = MmioRead32 (B + 28); D = B + 32;
  } else {
    *Type = (W >> 8) & 0xFF; Confirm = (W >> 16) & 1; Src = MmioRead32 (B + 8) & 0xFFFF; SrcPort = MmioRead32 (B + 8) >> 16; DstPort = MmioRead32 (B + 12) >> 16; D = B + 16 + (W >> 24) * 4;
  }
  if (*Type == 4) {                                     /* new service */
    UINT32  Svc = MmioRead32 (D + 4);
    UINT32  i   = (Svc == 2) ? 0 : (Svc == 16) ? 1 : 2;
    mSvc[i][0] = Svc; mSvc[i][1] = MmioRead32 (D + 12); mSvc[i][2] = MmioRead32 (D + 16);
  } else if (*Type != 1) {
    Report ("  router packet type", *Type);
  }
  if (*Type == 1 && Confirm) {
    UINT32  R[5] = { 7, 1, DstPort, 0, 0 };
    Report ("  modem asks for confirmation", 0);
    GiveBuffer (Slot);
    Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);
    SendPacket (7, DstPort, Src, SrcPort, 20, 5, R);
    return TRUE;
  }
  GiveBuffer (Slot);
  Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);
  return TRUE;
}

/* Raw data of a memory read goes to Target. */
STATIC EFI_STATUS
ReadCrashMemory (IN UINT64 Address, IN UINT32 Length, OUT UINT8 *Target)
{
  UINT32      W[6] = { 0x11, 24, (UINT32)Address, (UINT32)(Address >> 32), Length, 0 };
  UINT32      Got = 0, Quiet = 0;
  EFI_STATUS  Status;

  if (mDump32) {
    W[0] = 0x0A; W[1] = 16; W[3] = Length;
  }
  TRY (SendWords (mDump32 ? 4 : 6, W));
  while (Got < Length && Quiet < 30000 && LinkIsUp ()) {
    UINT32  Entry, Slot, Bytes;

    Events ();
    if (mRxHead == mRxTail) {
      MicroSecondDelay (100);
      Quiet++;
      continue;
    }
    Quiet = 0;
    Entry = mRxFull[mRxTail++ % RX_COUNT];
    Slot  = Entry >> 16;
    Bytes = MIN (Entry & 0xFFFF, Length - Got);
    for (UINT32 i = 0; i < Bytes; i += 4) {
      *(UINT32 *)(Target + Got + i) = MmioRead32 (R_RX_BUF + Slot * RX_SIZE + i);
    }
    Got += Bytes;
    GiveBuffer (Slot);
    Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);
  }
  Status = (Got == Length) ? EFI_SUCCESS : EFI_TIMEOUT;
Fail:
  MmioWrite32 (WDT + 0x04, 1);
  return Status;
}

STATIC VOID
SaveCrashMemory (IN CHAR16 *Name, IN UINT32 Address, IN UINT32 Length)
{
  EFI_FILE_PROTOCOL  *File;
  EFI_STATUS         Status = EFI_SUCCESS;

  if (mEsp == NULL) {
    return;
  }
  if (!EFI_ERROR (mEsp->Open (mEsp, &File, Name, EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0))) {
    File->Delete (File);
  }
  if (EFI_ERROR (mEsp->Open (mEsp, &File, Name, EFI_FILE_MODE_CREATE | EFI_FILE_MODE_READ | EFI_FILE_MODE_WRITE, 0))) {
    return;
  }
  for (UINT32 At = 0; At < Length && !EFI_ERROR (Status); At += 0x8000) {
    UINTN  Part = MIN (0x8000U, Length - At);
    Status = ReadCrashMemory (Address + At, (UINT32)Part, (UINT8 *)(UINTN)mData);
    if (!EFI_ERROR (Status)) {
      Status = File->Write (File, &Part, (VOID *)(UINTN)mData);
    }
  }
  File->Close (File);
  Report ("  saved memory at", Address);
  Report ("    result", (UINT32)Status);
  Step ("  -");
}

STATIC VOID
CrashMemory (VOID)
{
  UINT32  P[8], Slot, Table = 0, Bytes = 0, Count = 0;

  for (UINT32 Ms = 0; Ms < 20000 && LinkIsUp (); Ms++) {
    if (Ms % 500 == 0) {
      MmioWrite32 (WDT + 0x04, 1);
    }
    Events ();
    if (mRxHead == mRxTail) {
      MicroSecondDelay (1000);
      continue;
    }
    Slot = mRxFull[mRxTail++ % RX_COUNT] >> 16;
    for (UINT32 i = 0; i < 8; i++) {
      P[i] = MmioRead32 (R_RX_BUF + Slot * RX_SIZE + 4 * i);
    }
    GiveBuffer (Slot);
    Doorbell (BAR0 + MmioRead32 (BAR0 + 0x18) + 8 * mChRx, R_RX + (mRxNext % 128) * 16);
    Report ("boot loader says", P[0]);
    if (P[0] == 1) {
      UINT32  Answer[12] = { 2, 0x30, P[2], P[3], 0, P[5] };
      Report ("  mode (0 = wants images, 2 = has crash memory)", P[5]);
      if (P[5] == 0) {
        return;
      }
      SendWords (12, Answer);
    } else if (P[0] == 0x10 || P[0] == 9) {
      mDump32 = (P[0] == 9);
      Table   = P[2];
      Bytes   = mDump32 ? P[3] : P[4];
      break;
    } else {
      Report ("  word", P[2]);
    }
  }
  if (Table == 0 || Bytes == 0 || Bytes > 0x4000) {
    Report ("no crash table", Bytes);
    return;
  }
  Report ("crash table at", Table);
  Report ("  bytes", Bytes);
  if (EFI_ERROR (ReadCrashMemory (Table, Bytes, (UINT8 *)(UINTN)mData))) {
    Report ("  not readable", 0);
    return;
  }
  SaveFile (L"\\umi-crash-table.bin", (VOID *)(UINTN)mData, Bytes);
  Count = Bytes / 64;
  Report ("  parts", Count);
  Step ("saving crash memory");
  SaveCrashMemory (L"\\umi-crash-smem.bin", 0x8FE00000, 0x180000);
  SaveCrashMemory (L"\\umi-crash-apps.bin", 0x80700000, 0x8E0000);
}

STATIC VOID
Probe (IN EFI_PHYSICAL_ADDRESS Sbl, IN UINTN SblSize)
{
  UINT32      Hello[5] = { 2, 0, 0, 0, 0 }, Type, Start, Next, Sent = 0, Answers = 0, Services = 0, End = 0;
  EFI_STATUS  Status;

  Step ("PROBE: modem system runs, our own host");
  mChTx = 20; mChRx = 21;
  mCmdNext = mTxNext = mRxNext = mTxDone = mCmdDone = mCmdCode = mRxHead = mRxTail = 0;
  TRY (StartMhi ());
  Report ("EFS channels", (UINT32)EfsStart ());
  TRY (SendPacket (2, 0xFFFFFFFE, 0xFFFFFFFF, 0xFFFFFFFE, 20, 5, Hello));
  Start = Now ();
  while (Now () - Start < 60000 && !ErrFatal ()) {     /* until DMS and LOC are there and the list was quiet for 3 s */
    if (TakePacket (&Type)) {
      if (Type == 4) {
        Services++;
      }
      End = Now ();
    } else if (mSvc[0][0] != 0 && mSvc[1][0] != 0 && Now () - End > 3000) {
      break;
    }
    MmioWrite32 (WDT + 0x04, 1);
    MicroSecondDelay (200);
  }
  Report ("services", Services);
  Report ("  after ms", Now () - Start);
  Report ("  DMS port", mSvc[0][2]);
  Report ("  EFS saves so far", mESyncs);
  Step ("requests every 2 s");
  Start = Now ();
  for (Next = Start; Now () - Start < 60000 && !ErrFatal () && LinkIsUp (); ) {
    if (mSvc[0][0] == 2 && (INT32)(Now () - Next) >= 0) {
      UINT32  Q[2] = { 0x2D000000 | ((Sent + 1) << 8), 0 };              /* flags 0, number, message 0x002D, length 0 */
      Next += 2000;
      Sent++;
      if (EFI_ERROR (SendPacket (1, PROBE_PORT, mSvc[0][1], mSvc[0][2], 7, 2, Q))) {
        break;
      }
    }
    while (TakePacket (&Type)) {
      if (Type == 1) {
        Answers++;
      }
    }
    MmioWrite32 (WDT + 0x04, 1);
    MicroSecondDelay (200);
  }
  Report ("MODEM ERROR PIN (1 = crashed)", ErrFatal ());
  Report ("  after ms", Now () - Start);
  Report ("  requests", Sent);
  Report ("  answers", Answers);
  Report ("  MHI status", ModemRead (BAR0 + 0x48));
  for (UINT32 i = 0x128; i <= 0x13C; i += 4) {
    Report ("  register block word", ModemRead (BAR0 + i));
  }
  Step ("probe part 1 finished");
  if (!ErrFatal ()) {
    return;
  }
  for (Start = Now (); Now () - Start < 8000 && (MmioRead32 (PIN (PIN_MDM_STATUS) + 4) & 1) != 0; ) {
    MmioWrite32 (WDT + 0x04, 1);
    MicroSecondDelay (1000);
  }
  Report ("status pin low after ms", Now () - Start);
  for (Start = Now (); Now () - Start < 1500; ) {
    MmioWrite32 (WDT + 0x04, 1);
    MicroSecondDelay (1000);
  }
  Pins ("pins before the boot loader");
  mChTx = 2; mChRx = 3;
  mCmdNext = mTxNext = mRxNext = mTxDone = mCmdDone = mCmdCode = mRxHead = mRxTail = 0;
  TryImage ("boot loader without modem reset", Sbl, SblSize);
  Step ("MHI of the boot loader");
  if (LinkIsUp () && ModemRead (BAR0 + 0x128) == 1) {
    TRY (StartMhi ());
    CrashMemory ();
  }
  Step ("PROBE finished");
  return;
Fail:
  Report ("PROBE failed", (UINT32)Status);
  Step ("PROBE finished");
}
