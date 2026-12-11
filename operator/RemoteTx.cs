using System;

namespace VisionRover
{
    // All commands are RC-100 button masks. Only this class writes command frames.
    internal sealed class RemoteTx
    {
        private readonly Action<byte[]> send;
        private readonly Func<long> milliseconds;
        private long releaseAt, lastTick;
        public int Mask { get; private set; }
        public const int JogBase = 0x410;
        public const int SideGrasp = 0x420, OverheadGrasp = 0x421, ArmHome = 0x422;
        public static bool IsJog(int mask) { return mask >= JogBase && mask < JogBase + 10; }
        private static bool IsHeld(int mask) { return IsJog(mask) || mask == 1 || mask == 2 || mask == 4 || mask == 8; }
        public const int AutoMask = 64 | 512;
        public const int PreviewMask = 64 | 16;
        public const int TeachMask = 64 | 32;
        public static int TeachTagMask(int id)
        {
            if (id < 1 || id > 3) throw new ArgumentOutOfRangeException("id");
            return TeachMask + id - 1;
        }
        public const int RecoverMask = 64 | 256;
        public bool Stopped { get { return Mask == 128; } }

        public RemoteTx(Action<byte[]> send, Func<long> milliseconds)
        {
            this.send = send;
            this.milliseconds = milliseconds;
            lastTick = milliseconds();
        }

        private void Emit()
        {
            byte low = (byte)Mask, high = (byte)(Mask >> 8);
            send(new byte[] { 0xff, 0x55, low, (byte)~low, high, (byte)~high });
        }

        public void Drive(int mask)
        {
            if (Mask != 0) return;
            Mask = mask;
            lastTick = milliseconds();
            Emit();
        }

        public void ReleaseDrive()
        {
            if (!IsHeld(Mask)) return;
            NeutralOrStop();
        }

        public void NeutralOrStop()
        {
            if (!Stopped) Mask = 0;
            Emit();
        }

        public void Click(int mask)
        {
            if (Mask != 0) return;
            Mask = mask;
            releaseAt = milliseconds() + 140;
            Emit();
        }

        public void Stop()
        {
            Mask = 128;
            Emit();
        }

        public void Recover()
        {
            if (Mask != 0 && !Stopped) return;
            Mask = RecoverMask;
            releaseAt = milliseconds() + 210;
            Emit();
        }

        public void Tick()
        {
            long now = milliseconds();
            if (Mask != 0 && !IsHeld(Mask) && !Stopped && now >= releaseAt) Mask = 0;
            // A paused UI must not resume an old drive after the robot watchdog expires.
            if (IsHeld(Mask) && now - lastTick > 300) Mask = 0;
            lastTick = now;
            Emit(); // Repeat neutral too, so a missed release can recover.
        }
    }
}
