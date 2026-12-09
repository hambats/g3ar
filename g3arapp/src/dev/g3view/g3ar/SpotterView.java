package dev.g3view.g3ar;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.view.View;

import java.util.ArrayList;
import java.util.List;

/**
 * Spotter map: a top-down view (north up) of g3ar's course, home point, drone and centipede, drawn from
 * the goggles' /data/local/tmp/g3ar/status.txt (metres from the first GPS fix, never coordinates):
 *   T secs | D n e up hdg | H n e on | G num n e up hdg isNext size | S n e up | L laps lapSecs best last bugsLeft
 */
public class SpotterView extends View {
    private static final class Gate { int num; float n, e, h, hdg, half = 2; boolean next; }

    private final Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
    private volatile String status = "";
    private volatile String note = "waiting for the goggles";

    public SpotterView(Context c) {
        super(c);
        setBackgroundColor(Color.rgb(12, 16, 20));
    }

    /** New status text from the goggles (or "" when g3ar is not running). */
    public void setStatus(String s, String note) {
        status = s == null ? "" : s;
        this.note = note;
        postInvalidate();
    }

    private static String fmtTime(float s) {
        if (s < 0) return "-:--.-";
        int m = (int) (s / 60);
        return String.format("%d:%04.1f", m, s - 60 * m);
    }

    @Override protected void onDraw(Canvas cv) {
        super.onDraw(cv);
        float w = getWidth(), h = getHeight();
        float[] drone = null;
        float[] home = null;
        List<Gate> gates = new ArrayList<>();
        List<float[]> segs = new ArrayList<>();
        float[] lap = null;
        for (String line : status.split("\n")) {
            String[] f = line.trim().split("\\s+");
            try {
                switch (f[0]) {
                    case "D": drone = new float[] {Float.parseFloat(f[1]), Float.parseFloat(f[2]), Float.parseFloat(f[3]), Float.parseFloat(f[4])}; break;
                    case "H": home = new float[] {Float.parseFloat(f[1]), Float.parseFloat(f[2])}; break;
                    case "G": {
                        Gate g = new Gate();
                        g.num = Integer.parseInt(f[1]);
                        g.n = Float.parseFloat(f[2]); g.e = Float.parseFloat(f[3]); g.h = Float.parseFloat(f[4]);
                        g.hdg = (float) Math.toRadians(Float.parseFloat(f[5]));
                        g.next = "1".equals(f[6]);
                        if (f.length > 7) g.half = Float.parseFloat(f[7]) / 2;
                        gates.add(g);
                        break;
                    }
                    case "S": segs.add(new float[] {Float.parseFloat(f[1]), Float.parseFloat(f[2])}); break;
                    case "L": lap = new float[] {Float.parseFloat(f[1]), Float.parseFloat(f[2]), Float.parseFloat(f[3]), Float.parseFloat(f[4]), Float.parseFloat(f[5])}; break;
                    default: break;
                }
            } catch (RuntimeException ignored) { }
        }
        // fit everything, at least 40 m across, north up
        float minN = Float.MAX_VALUE, maxN = -Float.MAX_VALUE, minE = Float.MAX_VALUE, maxE = -Float.MAX_VALUE;
        List<float[]> pts = new ArrayList<>(segs);
        if (drone != null) pts.add(drone);
        if (home != null) pts.add(home);
        for (Gate g : gates) pts.add(new float[] {g.n, g.e});
        for (float[] q : pts) { minN = Math.min(minN, q[0]); maxN = Math.max(maxN, q[0]); minE = Math.min(minE, q[1]); maxE = Math.max(maxE, q[1]); }
        if (pts.isEmpty()) { minN = minE = -20; maxN = maxE = 20; }
        float cn = (minN + maxN) / 2, ce = (minE + maxE) / 2;
        float span = Math.max(40, Math.max(maxN - minN, maxE - minE) * 1.25f);
        float top = 90, s = Math.min(w, h - top) / span;
        final float ox = w / 2, oy = top + (h - top) / 2;

        // grid every 10 m
        p.setStyle(Paint.Style.STROKE);
        p.setStrokeWidth(1);
        p.setColor(Color.rgb(34, 44, 52));
        float g0n = (float) Math.floor((cn - span) / 10) * 10, g0e = (float) Math.floor((ce - span) / 10) * 10;
        for (float v = g0e; v < ce + span; v += 10) cv.drawLine(ox + (v - ce) * s, top, ox + (v - ce) * s, h, p);
        for (float v = g0n; v < cn + span; v += 10) cv.drawLine(0, oy - (v - cn) * s, w, oy - (v - cn) * s, p);

        // gates: a 4 m bar across the flight direction, with a tick showing which way to fly
        p.setTextSize(30);
        for (Gate g : gates) {
            float rn = (float) -Math.sin(g.hdg), re = (float) Math.cos(g.hdg);
            float x = ox + (g.e - ce) * s, y = oy - (g.n - cn) * s;
            p.setStyle(Paint.Style.STROKE);
            p.setStrokeWidth(g.next ? 9 : 5);
            p.setColor(g.next ? Color.rgb(0, 255, 64) : Color.rgb(0, 120, 40));
            float hx = re * g.half * s, hy = -rn * g.half * s;
            cv.drawLine(x - hx, y - hy, x + hx, y + hy, p);
            float fx = (float) Math.sin(g.hdg) * 1.5f * s, fy = (float) -Math.cos(g.hdg) * 1.5f * s;
            cv.drawLine(x, y, x + fx, y + fy, p);
            p.setStyle(Paint.Style.FILL);
            p.setColor(Color.WHITE);
            cv.drawText(g.num + "  " + Math.round(g.h * 3.28084f) + " ft", x + 14, y - 14, p);
        }
        // home point (H marker)
        if (home != null) {
            float hx = ox + (home[1] - ce) * s, hy = oy - (home[0] - cn) * s;
            p.setStyle(Paint.Style.FILL);
            p.setColor(Color.rgb(10, 32, 42));
            cv.drawCircle(hx, hy, 18, p);
            p.setStyle(Paint.Style.STROKE);
            p.setStrokeWidth(3);
            p.setColor(Color.rgb(48, 232, 255));
            cv.drawCircle(hx, hy, 18, p);
            p.setStyle(Paint.Style.FILL);
            p.setColor(Color.WHITE);
            p.setTextSize(24);
            p.setTextAlign(Paint.Align.CENTER);
            cv.drawText("H", hx, hy + 8, p);
            p.setTextAlign(Paint.Align.LEFT);
        }
        // centipede
        p.setStyle(Paint.Style.FILL);
        p.setColor(Color.rgb(240, 128, 32));
        for (float[] q : segs) cv.drawCircle(ox + (q[1] - ce) * s, oy - (q[0] - cn) * s, Math.max(6, 1.0f * s), p);
        // drone: a triangle along the camera heading
        if (drone != null) {
            float x = ox + (drone[1] - ce) * s, y = oy - (drone[0] - cn) * s, a = (float) Math.toRadians(drone[3]);
            float dx = (float) Math.sin(a), dy = (float) -Math.cos(a);
            Path tri = new Path();
            tri.moveTo(x + dx * 30, y + dy * 30);
            tri.lineTo(x - dx * 14 - dy * 16, y - dy * 14 + dx * 16);
            tri.lineTo(x - dx * 14 + dy * 16, y - dy * 14 - dx * 16);
            tri.close();
            p.setColor(Color.rgb(0, 220, 255));
            cv.drawPath(tri, p);
            p.setColor(Color.WHITE);
            cv.drawText(Math.round(drone[2] * 3.28084f) + " ft", x + 24, y + 34, p);
        }
        // header
        p.setColor(Color.WHITE);
        p.setTextSize(40);
        String head;
        if (lap != null) {
            head = "LAP " + fmtTime(lap[1]) + "   BEST " + (lap[2] > 0 ? fmtTime(lap[2]) : "-") + "   LAPS " + (int) lap[0];
            if (lap[4] >= 0) head += "   BUGS " + (int) lap[4];
        } else {
            head = note;
        }
        cv.drawText(head, 20, 50, p);
        p.setTextSize(24);
        p.setColor(Color.GRAY);
        cv.drawText("N up, grid 10 m", w - 230, 50, p);
    }
}
