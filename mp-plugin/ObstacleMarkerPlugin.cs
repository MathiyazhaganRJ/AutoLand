using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using GMap.NET;
using GMap.NET.WindowsForms;
using GMap.NET.WindowsForms.Markers;
using MissionPlanner;
using MissionPlanner.Plugin;
using MissionPlanner.Utilities;
using Newtonsoft.Json;
using ZedGraph;

namespace ObstacleMarkerPlugin
{
    public class ObstacleItem
    {
        public string Name { get; set; }
        public double Lat { get; set; }
        public double Lon { get; set; }
        public double HeightAgl { get; set; }
        public double RadiusM { get; set; }
    }

    public class ObstacleMarkerPlugin : Plugin
    {
        private readonly List<ObstacleItem> _obstacles = new List<ObstacleItem>();
        private GMapOverlay _overlay;
        private ElevGraphForm _graphForm;

        public override string Name { get { return "Obstacle Marker & Elevation Graph"; } }
        public override string Version { get { return "1.0.0"; } }
        public override string Author { get { return "MathiyazhaganRJ"; } }

        public override bool Init() { return true; }

        public override bool Loaded()
        {
            try
            {
                _overlay = new GMapOverlay("ObstacleMarkerOverlay");
                if (Host.FPGMapControl != null && !Host.FPGMapControl.Overlays.Contains(_overlay))
                    Host.FPGMapControl.Overlays.Add(_overlay);

                if (Host.FPMenuMap != null)
                {
                    Host.FPMenuMap.Items.Add(new ToolStripSeparator());

                    var miAdd = new ToolStripMenuItem("Obstacles: Mark Obstacle Here...");
                    miAdd.Click += (s, e) => PromptAddObstacle(Host.FPMenuMapPosition);
                    Host.FPMenuMap.Items.Add(miAdd);

                    var miGraph = new ToolStripMenuItem("Obstacles: Show Elevation & Obstacles Graph");
                    miGraph.Click += (s, e) => ShowGraph();
                    Host.FPMenuMap.Items.Add(miGraph);

                    var miDel = new ToolStripMenuItem("Obstacles: Delete Nearest");
                    miDel.Click += (s, e) => DeleteNearest(Host.FPMenuMapPosition);
                    Host.FPMenuMap.Items.Add(miDel);

                    var miClear = new ToolStripMenuItem("Obstacles: Clear All");
                    miClear.Click += (s, e) => { _obstacles.Clear(); RedrawOverlay(); RefreshGraphIfOpen(); };
                    Host.FPMenuMap.Items.Add(miClear);

                    var miSave = new ToolStripMenuItem("Obstacles: Save (.json)...");
                    miSave.Click += (s, e) => SaveObstacles();
                    Host.FPMenuMap.Items.Add(miSave);

                    var miLoad = new ToolStripMenuItem("Obstacles: Load (.json)...");
                    miLoad.Click += (s, e) => LoadObstacles();
                    Host.FPMenuMap.Items.Add(miLoad);
                }
            }
            catch { }
            return true;
        }

        public override bool Loop() { return true; }

        public override bool Exit()
        {
            if (_graphForm != null && !_graphForm.IsDisposed) _graphForm.Close();
            return true;
        }

        private void PromptAddObstacle(PointLatLng pt)
        {
            using (var dlg = new AddObstacleDialog(_obstacles.Count + 1))
            {
                if (dlg.ShowDialog(Host.MainForm) == DialogResult.OK)
                {
                    _obstacles.Add(new ObstacleItem
                    {
                        Name = dlg.ObsName,
                        Lat = pt.Lat,
                        Lon = pt.Lng,
                        HeightAgl = dlg.HeightAgl,
                        RadiusM = dlg.RadiusM
                    });
                    RedrawOverlay();
                    RefreshGraphIfOpen();
                }
            }
        }

        private void DeleteNearest(PointLatLng pt)
        {
            if (_obstacles.Count == 0) return;
            int bestIdx = 0;
            double bestD = double.MaxValue;
            for (int i = 0; i < _obstacles.Count; i++)
            {
                double d = GeoHelper.DistM(pt.Lat, pt.Lng, _obstacles[i].Lat, _obstacles[i].Lon);
                if (d < bestD) { bestD = d; bestIdx = i; }
            }
            _obstacles.RemoveAt(bestIdx);
            RedrawOverlay();
            RefreshGraphIfOpen();
        }

        private void SaveObstacles()
        {
            using (var sfd = new SaveFileDialog { Filter = "Obstacles (*.json)|*.json", FileName = "obstacles.json" })
            {
                if (sfd.ShowDialog(Host.MainForm) == DialogResult.OK)
                    File.WriteAllText(sfd.FileName, JsonConvert.SerializeObject(_obstacles, Formatting.Indented));
            }
        }

        private void LoadObstacles()
        {
            using (var ofd = new OpenFileDialog { Filter = "Obstacles (*.json)|*.json" })
            {
                if (ofd.ShowDialog(Host.MainForm) == DialogResult.OK)
                {
                    var items = JsonConvert.DeserializeObject<List<ObstacleItem>>(File.ReadAllText(ofd.FileName));
                    _obstacles.Clear();
                    if (items != null) _obstacles.AddRange(items);
                    RedrawOverlay();
                    RefreshGraphIfOpen();
                }
            }
        }

        private void RedrawOverlay()
        {
            if (_overlay == null) return;
            _overlay.Markers.Clear();
            _overlay.Polygons.Clear();

            foreach (var obs in _obstacles)
            {
                var ring = new List<PointLatLng>();
                for (int a = 0; a < 24; a++)
                    ring.Add(GeoHelper.DestPoint(obs.Lat, obs.Lon, a * 15.0, obs.RadiusM));

                var poly = new GMapPolygon(ring, obs.Name);
                poly.Stroke = new Pen(Color.Red, 2f);
                poly.Fill = new SolidBrush(Color.FromArgb(65, 239, 68, 68));
                _overlay.Polygons.Add(poly);

                var mk = new GMarkerGoogle(new PointLatLng(obs.Lat, obs.Lon), GMarkerGoogleType.red_small);
                mk.ToolTipMode = MarkerTooltipMode.Always;
                mk.ToolTipText = string.Format("{0}: {1:F0}m", obs.Name, obs.HeightAgl);
                _overlay.Markers.Add(mk);
            }

            if (Host.FPGMapControl != null) Host.FPGMapControl.Refresh();
        }

        private void ShowGraph()
        {
            if (_graphForm == null || _graphForm.IsDisposed)
                _graphForm = new ElevGraphForm(Host, _obstacles);
            if (!_graphForm.Visible) _graphForm.Show(Host.MainForm);
            _graphForm.BringToFront();
            _graphForm.UpdatePlot();
        }

        private void RefreshGraphIfOpen()
        {
            if (_graphForm != null && !_graphForm.IsDisposed && _graphForm.Visible)
                _graphForm.UpdatePlot();
        }
    }

    internal static class GeoHelper
    {
        private const double EarthR = 6371000.0;

        public static PointLatLng DestPoint(double lat, double lon, double brgDeg, double distM)
        {
            double ang = distM / EarthR;
            double brg = brgDeg * Math.PI / 180.0;
            double lat1 = lat * Math.PI / 180.0, lon1 = lon * Math.PI / 180.0;
            double lat2 = Math.Asin(Math.Sin(lat1) * Math.Cos(ang) + Math.Cos(lat1) * Math.Sin(ang) * Math.Cos(brg));
            double lon2 = lon1 + Math.Atan2(Math.Sin(brg) * Math.Sin(ang) * Math.Cos(lat1),
                                            Math.Cos(ang) - Math.Sin(lat1) * Math.Sin(lat2));
            return new PointLatLng(lat2 * 180.0 / Math.PI, ((lon2 * 180.0 / Math.PI) + 540.0) % 360.0 - 180.0);
        }

        public static double DistM(double lat1, double lon1, double lat2, double lon2)
        {
            double dLat = (lat2 - lat1) * Math.PI / 180.0;
            double dLon = (lon2 - lon1) * Math.PI / 180.0;
            double n = dLat * EarthR;
            double e = dLon * EarthR * Math.Cos(((lat1 + lat2) * 0.5) * Math.PI / 180.0);
            return Math.Sqrt(n * n + e * e);
        }

        public static double BearingDeg(double lat1, double lon1, double lat2, double lon2)
        {
            double dLat = (lat2 - lat1) * Math.PI / 180.0;
            double dLon = (lon2 - lon1) * Math.PI / 180.0;
            double n = dLat * EarthR;
            double e = dLon * EarthR * Math.Cos(((lat1 + lat2) * 0.5) * Math.PI / 180.0);
            return (Math.Atan2(e, n) * 180.0 / Math.PI + 360.0) % 360.0;
        }

        public static void AlongAndCross(double lat0, double lon0, double brgDeg, double pLat, double pLon, out double along, out double cross)
        {
            double dLat = (pLat - lat0) * Math.PI / 180.0;
            double dLon = (pLon - lon0) * Math.PI / 180.0;
            double n = dLat * EarthR;
            double e = dLon * EarthR * Math.Cos(((lat0 + pLat) * 0.5) * Math.PI / 180.0);
            double brg = brgDeg * Math.PI / 180.0;
            along = n * Math.Cos(brg) + e * Math.Sin(brg);
            cross = Math.Abs(-n * Math.Sin(brg) + e * Math.Cos(brg));
        }
    }

    internal class AddObstacleDialog : Form
    {
        private readonly ComboBox _cmbType;
        private readonly TextBox _txtName;
        private readonly NumericUpDown _numH, _numR;

        public string ObsName { get { return _txtName.Text.Trim(); } }
        public double HeightAgl { get { return (double)_numH.Value; } }
        public double RadiusM { get { return (double)_numR.Value; } }

        public AddObstacleDialog(int nextIdx)
        {
            Text = "Mark Surveyed Obstacle";
            Size = new Size(270, 185);
            StartPosition = FormStartPosition.CenterParent;
            FormBorderStyle = FormBorderStyle.FixedDialog;
            MaximizeBox = false; MinimizeBox = false;
            BackColor = Color.FromArgb(30, 32, 36); ForeColor = Color.WhiteSmoke;

            var tbl = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, Padding = new Padding(10) };
            _cmbType = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = 130, BackColor = Color.FromArgb(18, 20, 24), ForeColor = Color.WhiteSmoke };
            _cmbType.Items.AddRange(new object[] { "Tree", "Building", "Tower", "Custom" });
            _cmbType.SelectedIndex = 0;

            _txtName = new TextBox { Text = "Tree" + nextIdx, Width = 130, BackColor = Color.FromArgb(18, 20, 24), ForeColor = Color.WhiteSmoke };
            _cmbType.SelectedIndexChanged += (s, e) => { _txtName.Text = _cmbType.SelectedItem.ToString() + nextIdx; };

            _numH = new NumericUpDown { Minimum = 1, Maximum = 500, Value = 20, Width = 130, BackColor = Color.FromArgb(18, 20, 24), ForeColor = Color.WhiteSmoke };
            _numR = new NumericUpDown { Minimum = 2, Maximum = 300, Value = 25, Width = 130, BackColor = Color.FromArgb(18, 20, 24), ForeColor = Color.WhiteSmoke };

            tbl.Controls.Add(new System.Windows.Forms.Label { Text = "Type:", AutoSize = true }, 0, 0); tbl.Controls.Add(_cmbType, 1, 0);
            tbl.Controls.Add(new System.Windows.Forms.Label { Text = "Label:", AutoSize = true }, 0, 1); tbl.Controls.Add(_txtName, 1, 1);
            tbl.Controls.Add(new System.Windows.Forms.Label { Text = "Height (m AGL):", AutoSize = true }, 0, 2); tbl.Controls.Add(_numH, 1, 2);
            tbl.Controls.Add(new System.Windows.Forms.Label { Text = "Radius (m):", AutoSize = true }, 0, 3); tbl.Controls.Add(_numR, 1, 3);

            var ok = new Button { Text = "Add", DialogResult = DialogResult.OK, BackColor = Color.YellowGreen, ForeColor = Color.Black, FlatStyle = FlatStyle.Flat };
            tbl.Controls.Add(ok, 1, 4);
            AcceptButton = ok;
            Controls.Add(tbl);
        }
    }

    internal class ElevGraphForm : Form
    {
        private readonly PluginHost _host;
        private readonly List<ObstacleItem> _obstacles;
        private readonly ZedGraphControl _zg;
        private readonly System.Windows.Forms.Label _lblNote;

        public ElevGraphForm(PluginHost host, List<ObstacleItem> obstacles)
        {
            _host = host;
            _obstacles = obstacles;
            Text = "Elevation & Obstacles Profile";
            Size = new Size(760, 440);
            StartPosition = FormStartPosition.CenterParent;
            BackColor = Color.FromArgb(27, 29, 34);
            ForeColor = Color.WhiteSmoke;

            _lblNote = new System.Windows.Forms.Label
            {
                Dock = DockStyle.Top, Height = 24, TextAlign = ContentAlignment.MiddleCenter,
                Font = new Font("Consolas", 8.5f, FontStyle.Bold), BackColor = Color.FromArgb(20, 22, 26)
            };
            var btnRefresh = new Button
            {
                Text = "Refresh from Flight Plan", Dock = DockStyle.Bottom, Height = 26,
                BackColor = Color.FromArgb(40, 44, 52), ForeColor = Color.WhiteSmoke, FlatStyle = FlatStyle.Flat
            };
            btnRefresh.Click += (s, e) => UpdatePlot();

            _zg = new ZedGraphControl { Dock = DockStyle.Fill };
            Controls.Add(_zg);
            Controls.Add(_lblNote);
            Controls.Add(btnRefresh);
        }

        public void UpdatePlot()
        {
            var pane = _zg.GraphPane;
            pane.CurveList.Clear();
            pane.GraphObjList.Clear();
            pane.Fill = new Fill(Color.FromArgb(27, 29, 34));
            pane.Chart.Fill = new Fill(Color.FromArgb(18, 20, 24));
            pane.Title.Text = "Mission Elevation & Surveyed Obstacles (SRTM)";
            pane.Title.FontSpec.FontColor = Color.WhiteSmoke;
            pane.XAxis.Title.Text = "Mission Distance (m)";
            pane.XAxis.Title.FontSpec.FontColor = Color.Silver;
            pane.XAxis.Scale.FontSpec.FontColor = Color.Silver;
            pane.XAxis.MajorGrid.IsVisible = true;
            pane.XAxis.MajorGrid.Color = Color.FromArgb(55, 60, 68);
            pane.YAxis.Title.Text = "Altitude rel. Home (m)";
            pane.YAxis.Title.FontSpec.FontColor = Color.Silver;
            pane.YAxis.Scale.FontSpec.FontColor = Color.Silver;
            pane.YAxis.MajorGrid.IsVisible = true;
            pane.YAxis.MajorGrid.Color = Color.FromArgb(55, 60, 68);
            pane.Legend.Fill = new Fill(Color.FromArgb(27, 29, 34));
            pane.Legend.FontSpec.FontColor = Color.WhiteSmoke;

            var wps = new List<PointLatLngAlt>();
            try
            {
                if (_host.MainForm != null && _host.MainForm.FlightPlanner != null && _host.MainForm.FlightPlanner.pointlist != null)
                {
                    foreach (var p in _host.MainForm.FlightPlanner.pointlist)
                    {
                        if (p != null && (Math.Abs(p.Lat) > 0.001 || Math.Abs(p.Lng) > 0.001))
                            wps.Add(p);
                    }
                }
            }
            catch { }

            if (wps.Count < 2)
            {
                _lblNote.Text = "Add at least 2 waypoints in Mission Planner Flight Plan to view profile.";
                _lblNote.ForeColor = Color.Silver;
                _zg.AxisChange(); _zg.Invalidate();
                return;
            }

            double homeMsl = srtm.getAltitude(wps[0].Lat, wps[0].Lng, 20.0).alt;
            var terrPts = new PointPairList();
            var pathPts = new PointPairList();
            double cumDist = 0.0;
            double minClear = double.MaxValue;
            string worstMsg = "";

            for (int i = 0; i < wps.Count - 1; i++)
            {
                var a = wps[i];
                var b = wps[i + 1];
                double legDist = GeoHelper.DistM(a.Lat, a.Lng, b.Lat, b.Lng);
                if (legDist < 1.0) continue;
                double brg = GeoHelper.BearingDeg(a.Lat, a.Lng, b.Lat, b.Lng);
                int steps = Math.Max(2, (int)Math.Ceiling(legDist / 30.0));

                for (int s = 0; s <= steps; s++)
                {
                    double frac = (double)s / steps;
                    double dAlong = legDist * frac;
                    var pt = GeoHelper.DestPoint(a.Lat, a.Lng, brg, dAlong);
                    double tRel = srtm.getAltitude(pt.Lat, pt.Lng, 20.0).alt - homeMsl;
                    double pAlt = a.Alt + (b.Alt - a.Alt) * frac;
                    double dTotal = cumDist + dAlong;
                    terrPts.Add(dTotal, tRel);
                    pathPts.Add(dTotal, pAlt);
                    minClear = Math.Min(minClear, pAlt - tRel);
                }

                foreach (var obs in _obstacles)
                {
                    double along, cross;
                    GeoHelper.AlongAndCross(a.Lat, a.Lng, brg, obs.Lat, obs.Lon, out along, out cross);
                    if (along >= 0 && along <= legDist && cross <= (50.0 + obs.RadiusM))
                    {
                        double frac = along / legDist;
                        double pAlt = a.Alt + (b.Alt - a.Alt) * frac;
                        double tRel = srtm.getAltitude(obs.Lat, obs.Lon, 20.0).alt - homeMsl;
                        double obsTop = tRel + obs.HeightAgl;
                        double clr = pAlt - obsTop;
                        if (clr < minClear) minClear = clr;
                        if (clr < 15.0)
                            worstMsg = string.Format("CONFLICT: {0} ({1:F0}m AGL) -> clearance = {2:F1}m!", obs.Name, obs.HeightAgl, clr);

                        var bar = new PointPairList { { cumDist + along, tRel }, { cumDist + along, obsTop } };
                        var obsLine = pane.AddCurve(obs.Name, bar, Color.OrangeRed, SymbolType.Circle);
                        obsLine.Line.Width = 4f;
                        obsLine.Symbol.Size = 5f;
                    }
                }
                cumDist += legDist;
            }

            var cTerr = pane.AddCurve("SRTM Terrain", terrPts, Color.IndianRed, SymbolType.None);
            cTerr.Line.Width = 2f;
            var cPath = pane.AddCurve("Planned Path", pathPts, Color.DeepSkyBlue, SymbolType.None);
            cPath.Line.Width = 2.2f;

            if (string.IsNullOrEmpty(worstMsg))
            {
                _lblNote.Text = string.Format("CLEAR: Min clearance = {0:F1} m above SRTM terrain & surveyed obstacles", minClear);
                _lblNote.ForeColor = Color.LightGreen;
            }
            else
            {
                _lblNote.Text = worstMsg;
                _lblNote.ForeColor = Color.LightCoral;
            }

            _zg.AxisChange();
            _zg.Invalidate();
        }
    }
}
