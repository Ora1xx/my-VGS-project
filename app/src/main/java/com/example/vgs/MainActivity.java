package com.example.vgs;

import android.app.Activity;
import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;

import android.view.Gravity;
import android.view.Surface;
import android.view.inputmethod.EditorInfo;
import android.view.inputmethod.InputMethodManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;
import android.text.InputType;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.nio.charset.StandardCharsets;
import java.util.Enumeration;
import java.util.Locale;

public class MainActivity extends Activity implements SensorEventListener {

    public MainActivity(Listener listener) {
        this.listener = listener;
    }

    private interface Listener  {

        void onInitFailed(String reason);
        void onCalibrationRequested();
        void onCalibrationComplete();
        void steering(float steeringValue, float angleRad);
    }

    //Sender constants
    private static final int UDP_PORT = 5000;
    private static final long SEND_INTERVAL_MS = 16L;
    private static final String TETHER_PHONE_IP = "192.168.42.129";
    private static final String TETHER_PC_SUBNET = "192.168.42.";


    //Steering constants
    private static final float MAX_ANGLE_RADIANS = (float) (Math.PI * 2.0);
    private static final float TWO_PI = (float) (Math.PI * 2.0);
    private static final double MAX_ANGLE_DEG = 90.0;
    private static final double MAX_ANGLE_RAD = Math.toRadians(MAX_ANGLE_DEG);
    private static final float DEADZONE = 0.02f;          // on normalised value
    private static final int CAL_SAMPLES = 100;
    private static final float CAL_ACC_STD_MAX = 0.15f;   // m/s^2
    private static final float CAL_GYRO_STD_MAX = 0.05f;  // rad/s
    private static final double INITIAL_UNCERTAINTY = 1.0;
    private static final double PROCESS_NOISE = 0.001;
    private static final double MEASUREMENT_NOISE = 0.05;
    private static final double MAX_DT = 0.5;             // seconds
    private static final float MIN_GRAVITY_XY = 2.0f;     // m/s^2, below this the XY projection is unreliable
    private static final float MAX_ACCEL_DEVIATION = 3.0f;
    private static final float ACCEL_SIGN = 1.0f;

    //Sensor variables
    private SensorManager sensorManager;
    private final Listener listener;
    private Sensor accelerometer;
    private Sensor gyroscope;
    private boolean active = false;

    //Steering variables
    private static final float STEEERING_DEADZONE_NORMALIZED = 0.03f;
    private float angle;
    private static final boolean INVERT_STEERING = false;


    //Transformed data variables
    private float ax, ay, az;
    private float gx, gy, gz;
    private boolean haveAccel = false;

    //Calibration variables
    private final float[][] acceloremeterSample = new float[CAL_SAMPLES][3];
    private final float[][] gyroscopeSamples = new float[CAL_SAMPLES][3];
    private float a0x;
    private float a0y;
    private float a0z;
    private float b0x;
    private float b0y;
    private float b0z;
    private int accelerometerCount =0;
    private int gyroscopeCount = 0;
    private boolean calibrating = false;
    private boolean calibrated = false;

    //Cnnection
    private enum ConnectionMode  {LAN, USB_TETHERING};
    private ConnectionMode connectionMode = ConnectionMode.LAN;

    //UI variables
    private Button btnModeLan;
    private Button btnModeUSB;
    private TextView modeHintText;
    private EditText ipInput;
    private TextView statusText;
    private TextView steeringText;
    private TextView packetsSentText;
    private Button startButton;
    private Button stopButton;

    //Processor variables
    private final Handler mainHandler = new Handler(Looper.getMainLooper());

    private final Object senderLock = new Object();
    private volatile boolean running = false;

    private long senderGeneration = 0L;

    private volatile Thread senderThread;
    private volatile DatagramSocket senderSocket;
    private volatile long packetSequence = 0L;
    private volatile float lastSentSteering = 0.0f;

    private static final int UI_UPDATE_EVERY_N_PACKETS = 15;

    //Filter State
    private long previousTimeStampNs;
    private double previousAngle;
    private double previousUncertainty = INITIAL_UNCERTAINTY;
    public VgsSteeringSensor(Context context, Listener listener)  {

        this.sensorManager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        this.listener = listener;
    }


    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(buildContent());
        updateModeUi();
        startButton.setEnabled(true);

        sensorManager = (SensorManager) getSystemService(SENSOR_SERVICE);
        accelerometer = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        gyroscope = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);

        if(sensorManager == null)  {
            statusText.setText( "sensor is not available");
        }

        if(accelerometer == null || gyroscope == null)  {
            statusText.setText("Accelorometer or gyroscope not available");
        }

        sensorManager.registerListener(this, accelerometer, SensorManager.SENSOR_DELAY_GAME);
        sensorManager.registerListener(this, gyroscope, SensorManager.SENSOR_DELAY_GAME);

        active = true;
        beginCalibration();

    }

    @Override
    protected void onResume() {
        super.onResume();
    }

    @Override
    protected void onPause() {
        super.onPause();
        stopSending("Paused");  //new change
        if(sensorManager !=null) {
            sensorManager.unregisterListener(this);
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        mainHandler.removeCallbacksAndMessages(null);
        shutDownSender();
    }

    @Override
    public void onSensorChanged(SensorEvent event) {
        if(!active)  {
            return;
        }
        if(event.sensor.getType() == Sensor.TYPE_ACCELEROMETER )  {
            float rawAx = event.values[0];
            float rawAy = event.values[1];
            float rawAz = event.values[2];

            //transformed points
            float ax = rawAy;
            float ay = -rawAx;
            float az = rawAz;

            haveAccel = true;

            if(calibrating && accelerometerCount < CAL_SAMPLES)  {
                acceloremeterSample[accelerometerCount][0] = ax;
                acceloremeterSample[accelerometerCount][1] = ay;
                acceloremeterSample[accelerometerCount][2] = az;
                accelerometerCount++;
                TryfinishCalibration(event.timeStamp);

            }
            return;

        }
        if(event.sensor.getType() == Sensor.TYPE_GYROSCOPE)  {

            float rawGx = event.values[0];
            float rawGy = event.values[1];
            float rawGz = event.values[2];
            gx = rawGy;
            gy =-rawGx;
            gz =rawGz;

            if(calibrating && gyroscopeCount < CAL_SAMPLES)  {
                gyroscopeSamples[gyroscopeCount][0] = gx;
                gyroscopeSamples[gyroscopeCount][1] = gy;
                gyroscopeSamples[gyroscopeCount][2] = gz;
                gyroscopeCount++;
                TryfinishCalibration(event.timeStamp);
            }
            return;
        }
        if(!calibrated && !haveAccel )  {
            return;
        }
        float correctedGz = gz - b0z;

        //gyroscpe prediction
        double dt = (event.timestamp - previousTimeStampNs * 1e-9);
        previousTimeStampNs = event.timestamp;

        double deltaAngle = correctedGz * dt;
        double predictedAngle = previousAngle + deltaAngle;
        double predictUncrtainity = previousUncertainty + PROCESS_NOISE;

        //accelerometer measurement
        float estimateAngle;
        float estimateUncertainty;

        float gravXY = (float) Math.hypot(ax, ay);
        float totalG = (float) Math.sqrt(ax * ax + ay * ay + az * az);
        boolean accelerometerValid = gravXY >= MIN_GRAVITY_XY && Math.abs(totalG - SensorManager.GRAVITY_EARTH) <= MAX_ACCEL_DEVIATION;

        if(accelerometerValid)  {
            float cross = a0x * ay - a0y * ax;
            float dot = a0x * ax + a0y * ay;
            float accelerometerAngle = (float) (ACCEL_SIGN * Math.atan2(cross, dot));
            //Kalman filter
            double residual = wrapAngle(accelerometerAngle - predictedAngle);
            double K = predictUncrtainity / (predictUncrtainity + MEASUREMENT_NOISE);
            estimateAngle = (float)  (predictedAngle + K * residual);
            estimateUncertainty = (float)((1.0 - K) * predictUncrtainity);
            float steeringValue = normalizedAngle(estimateAngle);
        }
        else  {
            estimateAngle = -1;
            estimateUncertainty = -1;
            float steeringValue = normalizedAngle(estimateAngle);
        }


        steeringText.setText(String.format(Locale.US, "Steering: %.3f", steeringValue));
    }

    public void onAccuracyChanged(Sensor sensor, int accuracy) {
    }



    private ScrollView buildContent()  {

        ScrollView scrollView = new ScrollView(this);
        scrollView.setFillViewport(true);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setGravity(Gravity.TOP);
        root.setPadding(12, 8, 12, 8);
        root.setFocusableInTouchMode(true);

        LinearLayout modeRow = new LinearLayout(this);
        modeRow.setOrientation(LinearLayout.HORIZONTAL);
        modeRow.setGravity(Gravity.CENTER);

        LinearLayout informationRow = new LinearLayout(this);
        informationRow.setOrientation(LinearLayout.HORIZONTAL);
        informationRow.setGravity(Gravity.TOP);


        LinearLayout connectionColumn = new LinearLayout(this);
        connectionColumn.setOrientation(LinearLayout.VERTICAL);
        connectionColumn.setGravity(Gravity.TOP);


        LinearLayout telemetryColumn = new LinearLayout(this);
        telemetryColumn.setOrientation(LinearLayout.VERTICAL);
        telemetryColumn.setGravity(Gravity.TOP);


        TextView title = new TextView(this);
        title.setText("VGS UDP sender");
        title.setTextSize(20f);
        title.setGravity(Gravity.START);
        root.addView(title, matchWidth());

        btnModeLan = new Button(this);
        btnModeLan.setText("LAN");
        btnModeLan.setOnClickListener(v -> {
            connectionMode = ConnectionMode.LAN;
            updateModeUi();
        });
        modeRow.addView(btnModeLan, weightedColumns());

        btnModeUSB = new Button(this);
        btnModeUSB.setText("USB Tethering");
        btnModeUSB.setOnClickListener(v -> {
            connectionMode = ConnectionMode.USB_TETHERING;
            updateModeUi();
        });
        modeRow.addView(btnModeUSB, wightedButton());
        root.addView(modeRow, matchWidth());

        modeHintText = new TextView(this);
        modeHintText.setTextSize(11f);
        modeHintText.setPadding(4,2,4,4);
        root.addView(modeHintText, matchWidth());

        ipInput = new EditText(this);
        ipInput.setHint("PC IP address:");
        ipInput.setSingleLine(true);
        ipInput.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        ipInput.setImeOptions(EditorInfo.IME_ACTION_DONE);
        ipInput.setOnEditorActionListener((view, actionId, event) -> {
            if(actionId == EditorInfo.IME_ACTION_DONE)  {
                hideKeyboard();
                ipInput.clearFocus();
                root.requestFocus();
                return true;
            }
            return false;
        });
        connectionColumn.addView(ipInput, matchWidth());

        statusText = new TextView(this);
        statusText.setText("Port: " + UDP_PORT);
        statusText.setGravity(Gravity.START);
        statusText.setPadding(0,4,0, 4);
        connectionColumn.addView(statusText, matchWidth());

        steeringText = new TextView(this);
        steeringText.setText("Steering: 0");
        steeringText.setTextSize(20f);
        steeringText.setGravity(Gravity.CENTER);
        steeringText.setPadding(0, 24, 0, 12);
        telemetryColumn.addView(steeringText, matchWidth());

        packetsSentText = new TextView(this);
        packetsSentText.setText("Packets sent: 0");
        packetsSentText.setGravity(Gravity.CENTER);
        packetsSentText.setPadding(0, 4, 0, 4);
        telemetryColumn.addView(packetsSentText, matchWidth());

        informationRow.addView(connectionColumn, weightedColumns());
        informationRow.addView(telemetryColumn, weightedColumns());
        root.addView(informationRow, matchWidth());


        LinearLayout controls = new LinearLayout(this);
        controls.setOrientation(LinearLayout.HORIZONTAL);
        controls.setGravity(Gravity.CENTER);

        Button calibrationButton = new Button(this);
        calibrationButton.setText("Calibrate");
        calibrationButton.setOnClickListener(v -> {
            neutralRollRadians = latestRawRadians;
            statusText.setText("Calibrated");
        });
        controls.addView(calibrationButton, wightedButton());


        startButton = new Button(this);
        startButton.setText("Start");
        startButton.setOnClickListener(v -> startSending());
        controls.addView(startButton, wightedButton());

        stopButton = new Button(this);
        stopButton.setText("Stop");
        stopButton.setEnabled(false);
        stopButton.setOnClickListener(v -> stopSending("Stopped"));
        controls.addView(stopButton, wightedButton());

        root.addView(controls, matchWidth());
        scrollView.addView(root, new ScrollView.LayoutParams(ScrollView.LayoutParams.MATCH_PARENT, ScrollView.LayoutParams.WRAP_CONTENT));

        root.requestFocus();

        return scrollView;

    }

    private void updateModeUi()  {
        boolean isUSB = (connectionMode == ConnectionMode.USB_TETHERING);

        btnModeLan.setAlpha(isUSB ? 0.45f : 1.0f);
        btnModeUSB.setAlpha(isUSB ? 1.0f : 0.45f);

        if(isUSB)  {
            String phoneIp = detectUSBTetheringIp();
            if(phoneIp != null)  {
                modeHintText.setText("USB Tethering: " + phoneIp + "\nOn PC run: ipComfig > remote NDIS adapter IPv4\n" + "Enter that IP below (e.g. " + TETHER_PC_SUBNET + "x");
            }
            else {
                modeHintText.setText("USB tethering not detected. Enable it in\n" +"settings > Connection > Mobile Hotspot > USB tethering \n" + "Expected phone IP:" + TETHER_PHONE_IP);
            }
            ipInput.setText("PC tethering IP(192.168.42.x)");
        }
        else {
            modeHintText.setText("WIFI mode - Phone and PC must be on the same network.");
            ipInput.setHint("PC IP address(e.g. 192.168.1.x)");
        }
    }

    private String detectUSBTetheringIp()  {
        try {
            Enumeration<NetworkInterface> interfaces = NetworkInterface.getNetworkInterfaces();
            if(interfaces == null)  {
                return null;
            }

            while(interfaces.hasMoreElements())  {
                NetworkInterface iface = interfaces.nextElement();
                if(!iface.isUp() || iface.isLoopback())  {
                    continue;
                }

                String name = iface.getName().toLowerCase(Locale.US);
                if(!name.startsWith("rndis") && !name.startsWith("usb"))  {
                    continue;
                }

                Enumeration<InetAddress> addrs = iface.getInetAddresses();
                while(addrs.hasMoreElements())  {
                    InetAddress addr = addrs.nextElement();
                    if(addr instanceof Inet4Address && addr.isLoopbackAddress())  {
                        return addr.getHostAddress();
                    }
                }

            }
        }
        catch(Exception ignored) {

        }
        return null;
    }
    private void startSending() {
        String host = ipInput.getText().toString().trim();
        if (host.isEmpty()) {
            statusText.setText("Enter the Windows PC IP address");
            return;
        }

        if(!host.matches("\\d{1,3}\\.\\d{1,3}\\.\\d{1,3}\\.\\d{1,3}"))  {
            statusText.setText("Invalid IP address: Use IPv4 format!");
            return;
        }

        if(connectionMode == connectionMode.USB_TETHERING && !host.startsWith(TETHER_PC_SUBNET))  {
        statusText.setText("IP does not match tethering subnet" + TETHER_PC_SUBNET + "x - sending anyway.");
        }

        hideKeyboard();
        ipInput.clearFocus();
        shutDownSender();

        packetsSentText.setText("Packets sent: 0");
        startButton.setEnabled(false);
        stopButton.setEnabled(true);
        statusText.setText((connectionMode == ConnectionMode.USB_TETHERING ? "USB Tethering" : "LAN") + "sending to " + host + ":" + UDP_PORT);

        long generation;
        Thread thread;
        synchronized (senderLock)  {

            generation = ++senderGeneration;
            running = true;
             thread = new Thread(() -> runSenderLoop(host, generation), "VGS-UDP-Sender");
            senderThread = thread;
        }

        thread.start();
    }
    private void stopSending(String status)  {

        shutDownSender();

        if(startButton != null && stopButton != null)  {

            startButton.setEnabled(true);
            stopButton.setEnabled(false);
        }

        if(statusText != null)  {
            statusText.setText(status);
        }
    }

    private void shutDownSender()  {

        Thread thread;
        DatagramSocket socket;
        synchronized (senderLock)  {
            senderGeneration++;
            running = false;
            thread = senderThread;
            socket = senderSocket;
            senderThread = null;
            senderSocket = null;
        }

        if(socket != null)  {
            socket.close();
        }
        if(thread != null)  {
            thread.interrupt();
        }
    }

    private void runSenderLoop(String host, long generation)  {
        Thread currentThread = Thread.currentThread();
        DatagramSocket socket = null;
        try {
            InetAddress target = InetAddress.getByName(host);
            socket = new DatagramSocket();

            synchronized (senderLock)  {

                if(!isCurrentSenderLocked(currentThread, generation))  {
                    return;
                }
                senderSocket = socket;
            }

            long sequence = 0L;

            while(isCurrentSender(currentThread, generation))  {

                float steering = steeringValue;
                sequence++;
                String payload = buildInputPacket(sequence, steering);
                byte[] bytes = payload.getBytes(StandardCharsets.UTF_8);
                socket.send(new DatagramPacket(bytes, bytes.length, target, UDP_PORT));
                lastSentSteering = steering;
                if(sequence % UI_UPDATE_EVERY_N_PACKETS == 0) {
                    final long sentCount = sequence;
                    mainHandler.post(() -> {
                        if(isCurrentSender(currentThread, generation) && packetsSentText != null)  {
                            packetsSentText.setText("Packets sent: " + sentCount);
                        }
                    });
                }
                Thread.sleep(SEND_INTERVAL_MS);

            }
        }
        catch(InterruptedException ignored)  {
            currentThread.interrupt();
        }
        catch(Exception error)  {
            if(isCurrentSender(currentThread, generation))   {
                final String message = errorMessage(error);
                mainHandler.post(() -> showSenderError(generation, message));
            }
        }
        finally {
            if (socket != null) {
                socket.close();
            }

            synchronized (senderLock)  {
                if(senderSocket == socket) {
                    senderSocket = null;
                }
                if(senderThread == currentThread && senderGeneration == generation)  {
                    running = false;
                    senderThread = null;
                }
            }


        }

    }

    private boolean isCurrentSender(Thread thread, long generation)   {
        synchronized (senderLock)  {
            return isCurrentSenderLocked(thread,generation);
        }
    }

    private  boolean isCurrentSenderLocked(Thread thread, long generation)  {
        return running && thread == senderThread && generation == senderGeneration;
    }

    private void showSenderError(long generation, String message)   {
        Thread thread;
        DatagramSocket socket;
        synchronized (senderLock)  {
            if(senderGeneration != generation || running)  {
                return;
            }
        }

        senderGeneration++;
        running = false;
        thread = senderThread;
        socket = senderSocket;
        senderThread = null;
        senderSocket = null;

        if(socket !=  null)  {
            socket.close();
        }
        if(thread != null)   {
            thread.interrupt();
        }

        statusText.setText("UDP send failed: " + message);
        startButton.setEnabled(true);
        stopButton.setEnabled(false);
    }

    private String errorMessage(Exception error)  {
        String message = error.getMessage();
        return (message == null || message.trim().isEmpty()) ? error.getClass().getSimpleName() : message;
    }

    private String buildInputPacket(long sequence, float steering)  {
        return  "{"
                + "\"type\":\"input\","
                + "\"sequence\":" + sequence + ","
                + "\"steering\":" + steering + ","
                + "\"accelerator\":0,"
                + "\"brake\":0,"
                + "\"gearUp\":false,"
                + "\"gearDown\":false,"
                + "\"timestamp\":" + System.currentTimeMillis()
                + "}";

    }

    //Steering methods
    private float normalizedAngle(float estimatedAngle)  {
        double limited = Math.max(-MAX_ANGLE_RADIANS, estimatedAngle);
        float normalized = (float) (limited/MAX_ANGLE_RADIANS);
        if(Math.abs(normalized) < DEADZONE)  {
            normalized = 0.0f;
        }
        return (float) (normalized * 100);

    }

    private static float wrapAngle(float angle)  {
        while(angle > Math.PI)  {
            angle -= 2 * Math.PI;
        }
        while(angle < -Math.PI)  {
            angle += 2 * Math.PI;
        }
        return angle;
    }


    //Calibration methods
    private void beginCalibration()  {
        calibrated = false;
        calibrating = true;
        accelerometerCount = 0;
        gyroscopeCount = 0;
    }

    private void resetCalibration()  {

        beginCalibration();
    }

    private void tryFinishingCalibration(long timeStampNs) {
        if (accelerometerCount < CAL_SAMPLES || gyroscopeCount < CAL_SAMPLES) {
            return;
        }

        float[] accelerometerMean = mean(acceloremeterSample);
        float[] gyroscopeMean = mean(gyroscopeSamples);
        float[] gyroscopeStd = std(gyroscopeSamples);
        float[] accelerometerStd = std(acceloremeterSample);

        boolean stable = accelerometerStd[0] < CAL_ACC_STD_MAX && accelerometerStd[1] < CAL_ACC_STD_MAX && accelerometerStd[2] < CAL_ACC_STD_MAX;
        stable &= gyroscopeStd[0] < CAL_GYRO_STD_MAX && gyroscopeStd[1] < CAL_GYRO_STD_MAX && gyroscopeStd[2] < CAL_GYRO_STD_MAX;

        if (!stable) {
            accelerometerCount = -1;
            gyroscopeCount = -1;
            listener.onCalibrationRequested();
            return;
        }

        a0x = accelerometerMean[0];
        a0y = accelerometerMean[1];
        a0z = accelerometerMean[2];
        b0x = gyroscopeMean[0];
        b0y = gyroscopeMean[1];
        b0z = gyroscopeMean[2];

        previousAngle = 0;
        previousUncertainty = INITIAL_UNCERTAINTY;
        previousTimeStampNs = timeStampNs;
        calibrating = false;
        calibrated = true;
        listener.onCalibrationComplete();

    }

    private static float[] mean(float[][] s)  {
        float[] m = new float[3];
        for(float[] v : s) {
            m[0] += v[0];
            m[1] += v[1];
            m[2] += v[2];
        }
        for(int i = 0; i < 3; i++) {
            m[i] /= s.length;
        }
        return m;
    }

    private static float[] std(float[][] s, float[] m)  {
        float[] r = new float[3];
        for(float[] v : s)  {
            for(int i = 0; i < 3; i++) {
                float delta = v[i] - m[i];
                r[i] += delta * delta;
            }
        }
        for(int i = 0; i < 3; i++) {
            r[i] = (float) Math.sqrt(r[i] / s.length);
        }
        return r;
    }
    //UI Methods
    private LinearLayout.LayoutParams wightedButton()  {
        LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);
        params.setMargins(4, 0,4, 0);
        return params;
    }

    private LinearLayout.LayoutParams weightedColumns()  {

        LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f);

        params.setMargins(dp(4), 0,dp(4), 0);
        return params;

    }

    private LinearLayout.LayoutParams matchWidth()  {

        LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT,LinearLayout.LayoutParams.WRAP_CONTENT);
        params.setMargins(0, dp(3),0,dp(3));
        return params;
    }

    private void hideKeyboard()  {
        if(ipInput!= null)  {
            InputMethodManager inputMethodManager = (InputMethodManager) getSystemService(INPUT_METHOD_SERVICE);
            if(inputMethodManager != null) {
                inputMethodManager.hideSoftInputFromWindow(ipInput.getWindowToken(), 0);
            }
        }

    }

    private int dp(int value)   {
        return Math.round(value * getResources().getDisplayMetrics().density);
    }

}