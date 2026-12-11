using System;
using System.Collections.Generic;
using VisionRover;

// Compile with operator/RemoteTx.cs. No serial device is opened.
internal static class RemoteTxTests
{
    private static void Require(bool value, string detail)
    {
        if (!value) throw new Exception(detail);
    }

    public static void Main()
    {
        var masks = new List<int>();
        long now = 0;
        var tx = new RemoteTx(frame => {
            Require(frame.Length == 6 && frame[0] == 255 && frame[1] == 85, "RC header");
            Require((frame[2] ^ frame[3]) == 255 && (frame[4] ^ frame[5]) == 255, "RC complements");
            masks.Add(frame[2] | (frame[4] << 8));
        }, () => now);
        tx.Tick();
        Require(masks[0] == 0, "neutral on connect");
        var holdMasks = new List<int> {1,2,4,8};
        for (int joint = 0; joint < 5; joint++) {
            holdMasks.Add(RemoteTx.JogBase + joint*2);
            holdMasks.Add(RemoteTx.JogBase + joint*2 + 1);
        }
        foreach (int mask in holdMasks) {
            tx.Drive(mask);
            for (int i = 0; i < 15; i++) {
                now += 70; tx.Tick();
                Require(masks[masks.Count-1] == mask, "hold");
            }
            tx.ReleaseDrive();
            Require(masks[masks.Count-1] == 0, "release");
        }
        Require(RemoteTx.TeachTagMask(1)==96 && RemoteTx.TeachTagMask(2)==97 && RemoteTx.TeachTagMask(3)==98, "tag selector masks");
        foreach (int mask in new int[] {RemoteTx.SideGrasp,RemoteTx.OverheadGrasp,RemoteTx.ArmHome,RemoteTx.TeachTagMask(2),RemoteTx.TeachTagMask(3),16,32,64,256,512,RemoteTx.AutoMask,RemoteTx.PreviewMask,RemoteTx.TeachMask}) {
            tx.Click(mask);
            now += 70; tx.Tick();
            Require(masks[masks.Count-1] == mask, "arm press");
            tx.Drive(1);
            now += 70; tx.Tick();
            Require(masks[masks.Count-1] == 0, "arm release");
        }
        tx.Drive(8); now += 600; tx.Tick();
        Require(masks[masks.Count-1] == 0, "stale hold");
        tx.Drive(RemoteTx.JogBase); now += 350; tx.Tick();
        Require(tx.Mask == 0, "stale joint hold");
        tx.Drive(2); tx.NeutralOrStop();
        Require(masks[masks.Count-1] == 0, "disconnect");
        tx.Click(512); tx.Stop();
        tx.Click(16); tx.Drive(1); tx.ReleaseDrive();
        now += 600; tx.Tick(); tx.NeutralOrStop();
        Require(tx.Stopped && masks[masks.Count-1] == 128, "stop must override and latch");
        tx.Recover();
        Require(masks[masks.Count-1] == 320, "recovery chord");
        now += 70; tx.Tick(); tx.Drive(1);
        Require(tx.Mask == 320, "no drive during recovery pulse");
        now += 140; tx.Tick();
        Require(tx.Mask == 0, "recovery release");
        tx.Recover(); tx.Stop(); now += 220; tx.Tick();
        Require(tx.Stopped, "stop supersedes recovery");
        Console.WriteLine("PASS RC masks, complements, held drive, arm release, timeout and stop.");
    }
}
