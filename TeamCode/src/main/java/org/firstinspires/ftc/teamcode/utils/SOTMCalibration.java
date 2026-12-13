package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;
import java.util.Arrays;

/** Fixed-hood calibration. Edit in Panels with SOTM off, then toggle on to snapshot. */
@Configurable
public final class SOTMCalibration {
    private SOTMCalibration() {}

    // Measure from the Pedro pose origin to the selected goal in the field plane.
    // Use consecutive rows starting at 1. Unused trailing rows must be all zero.
    public static double D1_IN = 0, RPM1 = 0, FLIGHT1_S = 0;
    public static double D2_IN = 0, RPM2 = 0, FLIGHT2_S = 0;
    public static double D3_IN = 0, RPM3 = 0, FLIGHT3_S = 0;
    public static double D4_IN = 0, RPM4 = 0, FLIGHT4_S = 0;
    public static double D5_IN = 0, RPM5 = 0, FLIGHT5_S = 0;
    public static double D6_IN = 0, RPM6 = 0, FLIGHT6_S = 0;
    // Negative means unmeasured. This is separate from the LB pre-feed timer.
    public static double RELEASE_DELAY_S = -1;

    public static SOTMMath.ShotTable snapshot() {
        double[] distances = {D1_IN, D2_IN, D3_IN, D4_IN, D5_IN, D6_IN};
        double[] rpms = {RPM1, RPM2, RPM3, RPM4, RPM5, RPM6};
        double[] times = {FLIGHT1_S, FLIGHT2_S, FLIGHT3_S, FLIGHT4_S, FLIGHT5_S, FLIGHT6_S};
        int n = distances.length;
        while (n > 0 && distances[n-1] == 0 && rpms[n-1] == 0 && times[n-1] == 0) n--;
        return new SOTMMath.ShotTable(Arrays.copyOf(distances, n),
                Arrays.copyOf(rpms, n), Arrays.copyOf(times, n));
    }
}
