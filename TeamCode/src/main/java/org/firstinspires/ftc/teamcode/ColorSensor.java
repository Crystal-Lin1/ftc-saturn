package org.firstinspires.ftc.teamcode;

import android.graphics.Color;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Adaptive Color Sensor", group = "Sensor")
public class ColorSensor extends LinearOpMode {

    private NormalizedColorSensor sensor;

    @Override
    public void runOpMode() {
        sensor = hardwareMap.get(NormalizedColorSensor.class, "color_sensor");
        sensor.setGain(2);
        if (sensor instanceof SwitchableLight) {
            ((SwitchableLight) sensor).enableLight(true);
        }

        waitForStart();
        while (opModeIsActive()) {
            NormalizedRGBA c = sensor.getNormalizedColors();

            // Normalize by brightest channel -> hue depends on ratios, not intensity
            float max = Math.max(c.red, Math.max(c.green, c.blue));
            float[] hsv = new float[3];
            if (max > 0) {
                Color.RGBToHSV((int) (255 * c.red / max),
                        (int) (255 * c.green / max),
                        (int) (255 * c.blue / max), hsv);
            }

            double dist = (sensor instanceof DistanceSensor)
                    ? ((DistanceSensor) sensor).getDistance(DistanceUnit.CM) : -1;

            telemetry.addData("Hue", "%.1f", hsv[0]);
            telemetry.addData("Sat", "%.2f", hsv[1]);
            telemetry.addData("Alpha", "%.3f", c.alpha);
            telemetry.addData("Dist (cm)", "%.1f", dist);
            telemetry.addData("Detected", classify(hsv[0], hsv[1], dist));
            telemetry.update();
        }
    }

    private String classify(float hue, float sat, double distCm) {
        if (distCm < 0.5 || distCm > 4.5) return "Out of range";
        //the docs say the sensors detect within 2 cm but based on some testing it can be identified a
        //bit beyond that tho it depends on the color
        if (sat < 0.4f) return "Unknown";
        if (hue >= 160 && hue <= 230) return "Blue Nectar";
        if (hue < 50 || hue > 335)    return "Red Nectar";
        if (hue >= 90 && hue <= 130)  return "Yellow Pollen";
        return "Unknown";
    }
}