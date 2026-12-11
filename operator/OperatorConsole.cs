using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.IO.Ports;
using System.Windows.Forms;

namespace VisionRover
{
    internal sealed class OperatorConsole : Form, IMessageFilter
    {
        private static readonly Color Ink = Color.FromArgb(29, 40, 44);
        private static readonly Color Paper = Color.FromArgb(244, 244, 235);
        private static readonly Color Teal = Color.FromArgb(67, 89, 55);
        private static readonly Color Soft = Color.FromArgb(222, 230, 213);
        private static readonly Color Red = Color.FromArgb(158, 47, 43);
        private readonly ComboBox ports = new ComboBox();
        private readonly ComboBox teachId = new ComboBox();
        private readonly Panel controls = new Panel();
        private readonly Dictionary<int, Button> buttons = new Dictionary<int, Button>();
        private readonly HashSet<Keys> pressed = new HashSet<Keys>();
        private readonly Timer heartbeat = new Timer();
        private readonly Stopwatch clock = Stopwatch.StartNew();
        private readonly Button connect, refresh;
        private readonly Label status, last;
        private SerialPort port;
        private RemoteTx tx;
        private int mouseDrive, armedKey;
        private string lastCommand = "Neutral";

        public OperatorConsole()
        {
            Text = "Vision Rover Operator Console";
            using (Font preferred = new Font("Inter", 10))
                Font = new Font(preferred.Name == "Inter" ? "Inter" : "Segoe UI", 10);
            BackColor = Paper;
            AutoScaleDimensions = new SizeF(96, 96);
            AutoScaleMode = AutoScaleMode.Dpi;
            AutoScroll = true;
            FormBorderStyle = FormBorderStyle.FixedSingle;
            MaximizeBox = false;
            StartPosition = FormStartPosition.CenterScreen;
            ClientSize = new Size(1060, 602);

            Panel header = new Panel { BackColor = Ink, Bounds = new Rectangle(0, 0, 1060, 76) };
            Controls.Add(header);
            LabelAt(header, "Vision Rover   /   Operator Console", 22, 15, 640, 46, 21, Color.White);
            LabelAt(header, "ZIG   /   TRANSMIT ONLY", 833, 21, 210, 32, 10, Color.White);
            LabelAt(this, "Serial port", 24, 86, 116, 23, 10, Ink);
            ports.SetBounds(24, 113, 152, 30);
            ports.DropDownStyle = ComboBoxStyle.DropDownList;
            ports.AccessibleName = "Transmitter serial port";
            Controls.Add(ports);
            refresh = ButtonAt(this, "Refresh", 184, 109, 88, 36, Soft, Ink);
            connect = ButtonAt(this, "Connect", 280, 109, 114, 36, Teal, Color.White);
            status = LabelAt(this, "", 410, 86, 310, 62, 10, Ink);
            refresh.Click += delegate { RefreshPorts(); };
            connect.Click += delegate { if (port == null) OpenPort(); else ClosePort("Disconnected"); };
            ports.SelectedIndexChanged += delegate { connect.Enabled = ports.SelectedItem != null; };

            controls.SetBounds(16, 160, 1030, 310);
            Controls.Add(controls);
            LabelAt(controls, "Drive", 8, 0, 290, 33, 16, Ink);
            LabelAt(controls, "Hold an arrow to move. Release to stop.", 8, 33, 354, 28, 10, Ink);
            AddDrive(1, "↑   Forward", 117, 76);
            AddDrive(4, "←   Pivot", 8, 128);
            AddDrive(8, "Pivot   →", 226, 128);
            AddDrive(2, "↓   Reverse", 117, 180);
            LabelAt(controls, "Manipulator", 370, 0, 321, 33, 16, Ink);
            LabelAt(controls, "1 / 2   Park at 190 mm. Allow room for a right turn and 5 s of travel.", 370, 33, 330, 37, 10, Ink);
            AddAction(64, "3   Prepare", 370, 76, 154);
            AddAction(256, "5   Center joints", 531, 76, 158);
            AddAction(RemoteTx.SideGrasp, "1   Side grasp", 370, 128, 154);
            AddAction(RemoteTx.OverheadGrasp, "2   Overhead grasp", 531, 128, 158);
            AddAction(512, "6   Ball to deck", 370, 180, 319);

            AddAction(RemoteTx.PreviewMask, "P   Preview tag stop", 8, 240, 203);
            AddAction(RemoteTx.AutoMask, "A   Patrol and collect", 222, 240, 226);
            AddAction(RemoteTx.TeachMask, "T   Register / teach tag", 459, 240, 230);

            LabelAt(controls, "Teach tag ID", 459, 284, 118, 26, 10, Ink);
            teachId.SetBounds(578, 284, 110, 26);
            teachId.DropDownStyle = ComboBoxStyle.DropDownList;
            teachId.AccessibleName = "Teach tag ID";
            teachId.Items.AddRange(new object[] { "ID 1", "ID 2", "ID 3" });
            teachId.SelectedIndex = 0;
            controls.Controls.Add(teachId);
            teachId.SelectionChangeCommitted += delegate { buttons[RemoteTx.TeachMask].Focus(); };

            Panel divider = new Panel { BackColor = Soft, Bounds = new Rectangle(704, 2, 2, 303) };
            controls.Controls.Add(divider);
            LabelAt(controls, "Manual joints", 723, 0, 298, 33, 16, Ink);
            LabelAt(controls, "Hold to jog. Return to ready before presets.", 723, 34, 298, 34, 10, Ink);
            string[] joints = { "Shoulder   /   ID 8", "Elbow   /   ID 7", "Tilt   /   ID 6",
                                "Wrist roll   /   ID 15", "Gripper   /   ID 9" };
            for (int j = 0; j < joints.Length; j++) {
                int y = 70 + 38*j, code = RemoteTx.JogBase + 2*j;
                LabelAt(controls, joints[j], 723, y, 148, 32, 10, Ink);
                AddHold(code, j == 4 ? "Close" : "−", 871, y, 70, 32, joints[j] + " decrease");
                AddHold(code+1, j == 4 ? "Open" : "+", 948, y, 70, 32, joints[j] + " increase");
            }
            AddAction(RemoteTx.ArmHome, "Return to ready pose", 723, 263, 295);

            Button stop = ButtonAt(this, "Emergency stop    [4 / Space]", 24, 481, 552, 48, Red, Color.White);
            buttons.Add(128, stop);
            stop.MouseDown += delegate(object s, MouseEventArgs e) { if (e.Button == MouseButtons.Left) Emergency(); };
            stop.Click += delegate { Emergency(); };
            Button recover = ButtonAt(this, "Return to idle    [R]", 591, 481, 443, 48, Soft, Ink);
            buttons.Add(RemoteTx.RecoverMask, recover);
            recover.Click += delegate { Recover(); };
            last = LabelAt(this, "", 24, 537, 1010, 46, 10, Ink);
            heartbeat.Interval = 70;
            heartbeat.Tick += delegate { Transmit(t => t.Tick()); };
            Deactivate += delegate { CancelInput(); };
            FormClosing += delegate { ClosePort("Disconnected"); };
            FormClosed += delegate { heartbeat.Dispose(); Application.RemoveMessageFilter(this); };
            Application.AddMessageFilter(this);
            RefreshPorts();
            UpdateView();
        }

        private static Label LabelAt(Control parent, string text, int x, int y, int w, int h, int size, Color color)
        {
            Label label = new Label { Text = text, Bounds = new Rectangle(x,y,w,h),
                Font = new Font(parent.Font.FontFamily, size, size >= 16 ? FontStyle.Bold : FontStyle.Regular),
                ForeColor = color, TextAlign = ContentAlignment.MiddleLeft };
            parent.Controls.Add(label);
            return label;
        }

        private static Button ButtonAt(Control parent, string text, int x, int y, int w, int h, Color bg, Color fg)
        {
            Button b = new Button { Text = text, Bounds = new Rectangle(x,y,w,h),
                BackColor = bg, ForeColor = fg, FlatStyle = FlatStyle.Flat, UseVisualStyleBackColor = false };
            b.FlatAppearance.BorderSize = 0;
            parent.Controls.Add(b);
            return b;
        }

        private void AddDrive(int mask, string text, int x, int y)
        {
            AddHold(mask, text, x, y, 105, 46, text);
        }

        private void AddHold(int mask, string text, int x, int y, int width, int height, string description)
        {
            Button b = ButtonAt(controls, text, x, y, width, height, Soft, Ink);
            b.AccessibleName = description;
            buttons.Add(mask, b);
            b.MouseDown += delegate(object s, MouseEventArgs e) {
                if (e.Button != MouseButtons.Left) return;
                if (pressed.Count != 0) { CancelInput(); return; }
                mouseDrive = mask;
                b.Capture = true;
                Transmit(t => t.Drive(mask));
            };
            b.MouseUp += delegate(object s, MouseEventArgs e) {
                if (e.Button == MouseButtons.Left && mouseDrive == mask) CancelInput();
            };
            b.MouseCaptureChanged += delegate { if (!b.Capture && mouseDrive == mask) CancelInput(); };
        }

        private void AddAction(int mask, string text, int x, int y, int w)
        {
            Button b = ButtonAt(controls, text, x, y, w, 46, Soft, Ink);
            buttons.Add(mask, b);
            b.Click += delegate {
                if (pressed.Count == 0 && mouseDrive == 0) ClickAction(mask);
                else CancelInput();
            };
        }

        private void ClickAction(int mask)
        {
            int command = mask == RemoteTx.TeachMask ? RemoteTx.TeachTagMask(teachId.SelectedIndex + 1) : mask;
            Transmit(t => t.Click(command));
        }

        private void RefreshPorts()
        {
            string prior = ports.SelectedItem as string;
            ports.Items.Clear();
            try {
                string[] names = SerialPort.GetPortNames();
                Array.Sort(names, StringComparer.OrdinalIgnoreCase);
                ports.Items.AddRange(names);
                if (prior != null && ports.Items.Contains(prior)) ports.SelectedItem = prior;
                else if (names.Length == 1) ports.SelectedIndex = 0;
                status.Text = names.Length == 0 ? "No serial ports found. Connect a transmitter and refresh."
                                                : "Disconnected   ·   57,600 baud / 8N1";
            } catch (IOException) { status.Text = "Could not list serial ports. Try Refresh."; }
            connect.Enabled = ports.SelectedItem != null;
        }

        private void OpenPort()
        {
            if (ports.SelectedItem == null) return;
            port = new SerialPort((string)ports.SelectedItem, 57600, Parity.None, 8, StopBits.One);
            try {
                port.DtrEnable = true;  // USB CDC bridges, including Leonardo
                port.WriteTimeout = 100;
                port.Open();
                tx = new RemoteTx(WriteFrame, () => clock.ElapsedMilliseconds);
                lastCommand = "Neutral";
                tx.Tick();
                heartbeat.Start();
                status.Text = "Port open   ·   " + port.PortName + "   ·   57,600 baud";
                UpdateView();
            } catch (Exception e) {
                if (!PortError(e)) throw;
                ClosePort("Could not open the port. Check the cable and close other serial tools.");
            }
        }

        private static bool PortError(Exception e)
        {
            return e is IOException || e is UnauthorizedAccessException || e is InvalidOperationException
                || e is TimeoutException || e is ArgumentException;
        }

        private void WriteFrame(byte[] frame)
        {
            if (port.BytesToWrite > 12) throw new TimeoutException();
            port.Write(frame, 0, frame.Length);
        }

        private void Transmit(Action<RemoteTx> operation)
        {
            if (tx == null) return;
            int previous = tx.Mask;
            try {
                operation(tx);
                if (previous != tx.Mask) {
                    lastCommand = tx.Mask == 0 ? "Neutral" :
                        tx.Mask >= RemoteTx.TeachMask && tx.Mask <= RemoteTx.TeachTagMask(3)
                        ? "Teach tag ID " + (tx.Mask - RemoteTx.TeachMask + 1) : (buttons[tx.Mask].AccessibleName ?? buttons[tx.Mask].Text);
                    UpdateView();
                }
            } catch (Exception e) {
                if (!PortError(e)) throw;
                ClosePort("Transmission interrupted. Check the transmitter and reconnect.");
            }
        }

        private void UpdateView()
        {
            bool online = tx != null;
            controls.Enabled = online && !tx.Stopped;
            buttons[128].Enabled = online;
            buttons[RemoteTx.RecoverMask].Enabled = online && (tx.Mask == 0 || tx.Stopped);
            ports.Enabled = refresh.Enabled = !online;
            connect.Text = online ? "Disconnect" : "Connect";
            connect.Enabled = online || ports.SelectedItem != null;
            foreach (var pair in buttons) {
                if (pair.Key == 128) continue;
                bool active = online && (tx.Mask == pair.Key || (pair.Key == RemoteTx.TeachMask &&
                    tx.Mask >= RemoteTx.TeachMask && tx.Mask <= RemoteTx.TeachTagMask(3)));
                pair.Value.BackColor = active ? Teal : Soft;
                pair.Value.ForeColor = active ? Color.White : Ink;
            }
            last.Text = !online ? "Transmit idle" : tx.Stopped ? "Stop requested. Use Return to idle to clear the stop."
                                      : tx.Mask == RemoteTx.RecoverMask ? "Idle requested. Check the board LEDs before Prepare."
                                                             : "Transmitting: " + lastCommand;
        }

        private void ClosePort(string message)
        {
            heartbeat.Stop();
            pressed.Clear();
            mouseDrive = armedKey = 0;
            if (port != null) {
                try {
                    if (port.IsOpen && tx != null) tx.NeutralOrStop();
                } catch (Exception e) { if (!PortError(e)) throw; }
                try { port.Dispose(); } catch (Exception e) { if (!PortError(e)) throw; }
            }
            tx = null;
            port = null;
            status.Text = message;
            UpdateView();
        }

        private void CancelInput()
        {
            pressed.Clear();
            armedKey = mouseDrive = 0;
            Transmit(t => t.ReleaseDrive());
        }

        private void Emergency()
        {
            pressed.Clear();
            armedKey = mouseDrive = 0;
            Transmit(t => t.Stop());
        }

        private void Recover()
        {
            if (pressed.Count == 0 && mouseDrive == 0) Transmit(t => t.Recover());
        }

        private static int KeyMask(Keys key)
        {
            switch (key) {
                case Keys.Up: return 1;
                case Keys.Down: return 2;
                case Keys.Left: return 4;
                case Keys.Right: return 8;
                case Keys.D1: case Keys.NumPad1: return RemoteTx.SideGrasp;
                case Keys.D2: case Keys.NumPad2: return RemoteTx.OverheadGrasp;
                case Keys.D3: case Keys.NumPad3: return 64;
                case Keys.Space: case Keys.D4: case Keys.NumPad4: return 128;
                case Keys.D5: case Keys.NumPad5: return 256;
                case Keys.D6: case Keys.NumPad6: return 512;
                case Keys.A: return RemoteTx.AutoMask;
                case Keys.P: return RemoteTx.PreviewMask;
                case Keys.T: return RemoteTx.TeachMask;
                case Keys.R: return RemoteTx.RecoverMask;
                default: return 0;
            }
        }

        public bool PreFilterMessage(ref Message m)
        {
            const int KeyDown = 0x100, KeyUp = 0x101;
            if (tx == null || ActiveForm != this || (m.Msg != KeyDown && m.Msg != KeyUp)) return false;
            Keys key = (Keys)m.WParam.ToInt32();
            if (teachId.Focused && (key == Keys.Up || key == Keys.Down || key == Keys.Left || key == Keys.Right))
                return false;
            int mask = KeyMask(key);
            if (mask == 0) return false;
            if (m.Msg == KeyDown) {
                if ((m.LParam.ToInt64() & (1L << 30)) != 0) return true;
                if (mask == 128) Emergency();
                else if (mask == RemoteTx.RecoverMask && ModifierKeys == Keys.None) Recover();
                else if (!tx.Stopped && ModifierKeys == Keys.None && pressed.Add(key)) {
                    if (pressed.Count > 1 || mouseDrive != 0) {
                        armedKey = mouseDrive = 0;
                        Transmit(t => t.ReleaseDrive());
                    } else if (mask <= 8) Transmit(t => t.Drive(mask));
                    else if (tx.Mask == 0) armedKey = mask;
                }
            } else if (pressed.Remove(key)) {
                if (mask <= 8) Transmit(t => t.ReleaseDrive());
                else if (armedKey == mask) {
                    armedKey = 0;
                    ClickAction(mask);
                }
            }
            return true;
        }

        [STAThread]
        private static void Main()
        {
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new OperatorConsole());
        }
    }
}
