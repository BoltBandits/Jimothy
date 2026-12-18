import java.nio.file.*;
import java.util.*;
import java.util.regex.*;

/** Extract geometry without executing exported Java. */
public class ImportPedro {
    static final String NUMBER = "(-?\\d+(?:\\.\\d+)?)";
    static final String XY = "\\(\\s*" + NUMBER + "\\s*,\\s*" + NUMBER;
    static String point(Matcher m, int first) {
        double x = Double.parseDouble(m.group(first)), y = Double.parseDouble(m.group(first+1));
        if (x < 0 || x > 144 || y < 0 || y > 144) throw new IllegalArgumentException("Outside field");
        return x + ", " + y;
    }

    public static void main(String[] args) throws Exception {
        if (args.length != 2 || !args[1].matches("[A-Z][A-Za-z0-9]*"))
            throw new IllegalArgumentException("Run from simulator: java tools/ImportPedro.java export.java MyPaths");
        String java = Files.readString(Path.of(args[0])).replaceAll("(?s)/\\*.*?\\*/|//[^\\n]*", "");
        Map<String,String> points = new HashMap<>();
        Matcher pose = Pattern.compile("\\b(\\w+)\\s*=\\s*\\w+\\.of" + XY + "\\s*,[^;]+;").matcher(java);
        while (pose.find()) {
            if (points.put(pose.group(1),point(pose,2)) != null)
                throw new IllegalArgumentException("Duplicate pose " + pose.group(1));
        }
        Matcher route = Pattern.compile("Paths\\.(curve|line)\\s*\\(([^()]*)\\)").matcher(java);
        StringBuilder out = new StringBuilder("package org.firstinspires.ftc.teamcode.studentauto;\n\npublic final class " + args[1] + " {\n");
        int n = 0;
        while (route.find()) {
            List<String> coords = new ArrayList<>();
            for (String name : route.group(2).split(",")) {
                String xy = points.get(name.trim());
                if (xy == null) throw new IllegalArgumentException("Unknown pose: " + name);
                coords.add(xy);
            }
            if (coords.size()<2) throw new IllegalArgumentException("Missing endpoint");
            out.append("    public static final double[] CURVE_").append(++n)
               .append(" = {").append(String.join(", ",coords)).append("};\n");
        }
        long expected = Pattern.compile("Paths\\.(curve|line)\\s*\\(").matcher(java).results().count();
        if (n == 0 || n != expected || java.contains("new Bezier"))
            throw new IllegalArgumentException("Expected named poseFactory.of poses and Paths.line/curve calls");
        Path dest = Path.of("../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/studentauto", args[1]+".java");
        Files.writeString(dest,out.append("}\n"),StandardOpenOption.CREATE_NEW);
        System.out.println(n + " segments in source order. Geometry only, fixed heading. Check stops and branches.");
    }
}
