package com.example.vgs;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Bundle;
import android.widget.Button;
import android.widget.TextView;
import androidx.appcompat.app.AppCompatActivity;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;

public class MainActivity extends AppCompatActivity implements SensorEventListener {

    private SensorManager sensorManager;
    private Sensor rotationVectorSensor;

    private TextView tvAngle;
    private Button btnStart;
    private Button btnStop;

    private float currentSteeringAngle = 0.0f;
    private boolean isStreaming = false;

    private final String TARGET_IP = "192.168.42.96";
    private final int TARGET_PORT = 5555;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);

        tvAngle = findViewById(R.id.tv_angle);
        btnStart = findViewById(R.id.btn_start);
        btnStop = findViewById(R.id.btn_stop);

        sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);

        if (sensorManager != null) {
            rotationVectorSensor = sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR);
        }

        btnStart.setOnClickListener(v -> {
            if (!isStreaming) {
                startUdpStream();
            }
        });

        btnStop.setOnClickListener(v -> {
            isStreaming = false;
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        if (rotationVectorSensor != null) {
            sensorManager.registerListener(this, rotationVectorSensor, SensorManager.SENSOR_DELAY_GAME);
        }
    }

    @Override
    protected void onPause() {
        super.onPause();
        sensorManager.unregisterListener(this);
        isStreaming = false;
    }

    @Override
    public void onSensorChanged(SensorEvent event) {
        if (event.sensor.getType() == Sensor.TYPE_ROTATION_VECTOR) {
            // 1. Get the raw 3D matrix
            float[] rotationMatrix = new float[9];
            SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values);

            // 2. Create a new matrix for the remapped coordinates
            float[] remappedMatrix = new float[9];

            // 3. Remap the coordinate system for Landscape mode
            // This tells the sensor: "Treat the Y-axis as the X-axis, and the negative X-axis as the Y-axis"
            SensorManager.remapCoordinateSystem(rotationMatrix,
                    SensorManager.AXIS_Y,
                    SensorManager.AXIS_MINUS_X,
                    remappedMatrix);

            // 4. Extract the orientation from the NEW remapped matrix, not the raw one
            float[] orientation = new float[3];
            SensorManager.getOrientation(remappedMatrix, orientation);

            // 5. Calculate the angle. Index 2 (Roll) is now locked to 2D steering
            currentSteeringAngle = (float) Math.toDegrees(orientation[2]);

            // Optional: Invert the angle if steering left goes positive instead of negative
            // currentSteeringAngle = currentSteeringAngle * -1;

            tvAngle.setText(String.format("Angle: %.1f", currentSteeringAngle));
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }

    private void startUdpStream() {
        isStreaming = true;

        new Thread(() -> {
            try {
                DatagramSocket socket = new DatagramSocket();
                InetAddress address = InetAddress.getByName(TARGET_IP);

                while (isStreaming) {
                    String payLoad = "STEER:" + currentSteeringAngle;
                    byte[] buffer = payLoad.getBytes();

                    DatagramPacket packet = new DatagramPacket(buffer, buffer.length, address, TARGET_PORT);
                    socket.send(packet);

                    Thread.sleep(16);
                }

                socket.close();
            } catch (Exception e) {
                e.printStackTrace();
                isStreaming = false;
            }
        }).start();
    }
}