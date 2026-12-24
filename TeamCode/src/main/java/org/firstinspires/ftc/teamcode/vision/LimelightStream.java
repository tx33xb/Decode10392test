package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Bitmap;
import android.graphics.BitmapFactory;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.function.Consumer;
import org.firstinspires.ftc.robotcore.external.function.Continuation;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamServer;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;

/**
 * Shows the Limelight's own video (with its tag outlines) on the Driver Hub: while an OpMode using this is in INIT,
 * open the Driver Hub menu and choose Camera Stream. Only for testing; it uses some Control Hub CPU, so don't
 * run it in competition OpModes.
 *
 * The Control Hub reaches the Limelight over the USB cable at the address the SDK found it on, and reads its
 * MJPEG video from port 5800. Commands nothing.
 */
public class LimelightStream implements CameraStreamSource {

    private static final int STREAM_PORT = 5800;
    private static final int RETRY_MS = 1000;

    private final String url;
    private final Thread reader;
    private volatile boolean running = true;
    private volatile HttpURLConnection connection;
    private volatile byte[] latestJpeg; // newest whole frame; decoded only when the Driver Hub asks for one
    private volatile boolean connected = false;

    public LimelightStream(HardwareMap hardwareMap) {
        Limelight3A limelight = hardwareMap.tryGet(Limelight3A.class, LimelightVision.DEVICE_NAME);
        if (limelight == null) {
            throw new IllegalStateException("No Limelight 3A named \"" + LimelightVision.DEVICE_NAME + "\" in the robot config");
        }
        // Connection info is "<interface>:<ip address>".
        String info = limelight.getConnectionInfo();
        url = "http://" + info.substring(info.lastIndexOf(':') + 1) + ":" + STREAM_PORT + "/";

        reader = new Thread(this::readLoop, "LimelightStream");
        reader.setDaemon(true);
        reader.start();
        CameraStreamServer.getInstance().setSource(this);
    }

    /** True while video is arriving from the Limelight. */
    public boolean isConnected() {
        return connected;
    }

    public String getUrl() {
        return url;
    }

    public void stop() {
        running = false;
        HttpURLConnection c = connection;
        if (c != null) c.disconnect();
        reader.interrupt();
    }

    @Override
    public void getFrameBitmap(Continuation<? extends Consumer<Bitmap>> continuation) {
        byte[] jpeg = latestJpeg;
        Bitmap frame = jpeg == null ? null : BitmapFactory.decodeByteArray(jpeg, 0, jpeg.length);
        // Nothing yet: send a small black frame so the Driver Hub isn't left waiting.
        final Bitmap out = frame != null ? frame : Bitmap.createBitmap(160, 120, Bitmap.Config.RGB_565);
        continuation.dispatch(consumer -> consumer.accept(out));
    }

    private void readLoop() {
        while (running) {
            try {
                HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
                c.setConnectTimeout(RETRY_MS);
                c.setReadTimeout(2 * RETRY_MS);
                connection = c;
                try (InputStream in = new BufferedInputStream(c.getInputStream(), 64 * 1024)) {
                    readFrames(in);
                } finally {
                    c.disconnect();
                }
            } catch (IOException e) {
                // Limelight not up yet or unplugged: retry below.
            }
            connected = false;
            if (!running) break;
            try {
                Thread.sleep(RETRY_MS);
            } catch (InterruptedException e) {
                break;
            }
        }
    }

    /** Pulls whole JPEGs (FF D8 ... FF D9) out of the MJPEG stream, ignoring the multipart headers between them. */
    private void readFrames(InputStream in) throws IOException {
        ByteArrayOutputStream frame = new ByteArrayOutputStream(64 * 1024);
        boolean inFrame = false;
        int prev = -1;
        int b;
        while (running && (b = in.read()) != -1) {
            if (!inFrame) {
                if (prev == 0xFF && b == 0xD8) {
                    inFrame = true;
                    frame.reset();
                    frame.write(0xFF);
                    frame.write(0xD8);
                }
            } else {
                frame.write(b);
                if (prev == 0xFF && b == 0xD9) {
                    latestJpeg = frame.toByteArray();
                    connected = true;
                    inFrame = false;
                }
            }
            prev = b;
        }
    }
}
