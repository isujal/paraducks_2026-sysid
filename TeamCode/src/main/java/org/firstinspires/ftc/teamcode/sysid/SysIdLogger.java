package org.firstinspires.ftc.teamcode.sysid;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.Closeable;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.Map;

/*
 * Writes one test run to /sdcard/FIRST/sysid/<mechanism>_<test>_<date>_<time>.csv
 *
 *   # key=value          metadata lines (mechanism, type, units, test, ...)
 *   t,dt,volts_cmd,...   column header
 *   0.000,0.000,...      one row per loop
 *
 * Pull the files to the laptop with sim/tools/pull_logs.ps1.
 */
public class SysIdLogger implements Closeable {

    public static final File DIR = new File(AppUtil.ROOT_FOLDER, "sysid");

    public final File file;
    private final BufferedWriter out;
    private final StringBuilder line = new StringBuilder(256);

    public SysIdLogger(String mechanism, String test, Map<String, String> meta, String[] columns)
            throws IOException {
        //noinspection ResultOfMethodCallIgnored
        DIR.mkdirs();
        String stamp = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
        file = new File(DIR, mechanism + "_" + test + "_" + stamp + ".csv");
        out = new BufferedWriter(new FileWriter(file), 1 << 16);

        for (Map.Entry<String, String> entry : meta.entrySet()) {
            out.write("# " + entry.getKey() + "=" + entry.getValue());
            out.newLine();
        }
        line.setLength(0);
        for (int i = 0; i < columns.length; i++) {
            if (i > 0) line.append(',');
            line.append(columns[i]);
        }
        out.write(line.toString());
        out.newLine();
    }

    /** One row; values must be in the same order as the columns. */
    public void row(double... values) throws IOException {
        line.setLength(0);
        for (int i = 0; i < values.length; i++) {
            if (i > 0) line.append(',');
            line.append(values[i]);   // Double.toString: always '.' decimal, never locale commas
        }
        out.write(line.toString());
        out.newLine();
    }

    @Override
    public void close() throws IOException {
        out.flush();
        out.close();
    }
}
