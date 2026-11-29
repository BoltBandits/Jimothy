package org.firstinspires.ftc.teamcode;

/** Geometry imported from the user-created main-nominal-2.pp project. */
final class MainNominal2Curves {
    static final String GEOMETRY_SHA256 =
            "08031c3128bddc95c6f9051a697a7a60da4a5ca9a56f95318573177afe969726";
    // Physical starting pose from the latest Pedro project; no opening strafe.
    static final double FIELD_START_X = 55.347614285714286;
    static final double FIELD_START_Y = 7.7305;
    static final double FIELD_START_HEADING_DEGREES = 270.0;

    static final AutoBezierCurve FIRST_INTAKE = new AutoBezierCurve(
            0.0, 0.0,
            -11.303765809524, -14.672434333333,
            -3.930814, -31.294008285714,
            -9.7, -46.805714285714,
            0.0, 2.7);

    static final AutoBezierCurve SECOND_INTAKE = new AutoBezierCurve(
            -2.99041, -40.482630285714,
            -3.319976190476, 21.347142716827,
            -91.229079271921, -0.269460347888,
            -119.445092798189, 2.145843886860,
            -170.0, -170.0);

    static final AutoBezierCurve FINAL_PARK = new AutoBezierCurve(
            -120.287381258173, -10.606011388831,
            -125.134719079118, -31.990578855395,
            -133.769500000000, -32.578310695558,
            -107.201388642582, -49.614837177964,
            77.228326263006, 147.330397353051);

    private MainNominal2Curves() { }
}
