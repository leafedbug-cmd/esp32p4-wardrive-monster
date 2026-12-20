package lab.wardrive.survbeacon;

import android.app.Activity;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothManager;
import android.bluetooth.le.AdvertiseData;
import android.bluetooth.le.AdvertisingSet;
import android.bluetooth.le.AdvertisingSetCallback;
import android.bluetooth.le.AdvertisingSetParameters;
import android.bluetooth.le.BluetoothLeAdvertiser;
import android.content.Intent;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.os.ParcelUuid;
import android.util.Log;
import android.widget.TextView;

import java.nio.charset.StandardCharsets;

/**
 * Bench-test BLE advertiser for the wardrive-monster surveillance classifier.
 * Drive it over adb:
 *   adb shell am start -n lab.wardrive.survbeacon/.Main --es mode raven_uuid
 *   adb shell am start -n lab.wardrive.survbeacon/.Main --es mode stop
 * Each mode emits one legacy, non-connectable advertisement whose fields
 * mirror a fingerprint the nRF52840 sniffer / oui.c classifier match on.
 */
public class Main extends Activity {
    private static final String TAG = "SurvBeacon";
    private static final String BASE = "-0000-1000-8000-00805f9b34fb";

    private BluetoothAdapter adapter;
    private BluetoothLeAdvertiser adv;
    private AdvertisingSet currentSet;
    private AdvertisingSetCallback currentCb;
    private String origName;
    private TextView view;
    private final Handler ui = new Handler(Looper.getMainLooper());

    private static ParcelUuid u16(int v) {
        return ParcelUuid.fromString(String.format("0000%04x", v) + BASE);
    }

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        view = new TextView(this);
        view.setTextSize(22);
        view.setPadding(40, 120, 40, 40);
        setContentView(view);
        BluetoothManager bm = getSystemService(BluetoothManager.class);
        adapter = bm.getAdapter();
        adv = adapter.getBluetoothLeAdvertiser();
        handle(getIntent());
    }

    @Override
    protected void onNewIntent(Intent i) {
        super.onNewIntent(i);
        setIntent(i);
        handle(i);
    }

    private void status(String s) {
        Log.i(TAG, s);
        ui.post(() -> view.setText("Surv test beacon\n\n" + s));
    }

    private void handle(Intent i) {
        String mode = i != null ? i.getStringExtra("mode") : null;
        if (mode == null) mode = "idle";
        stopCurrent();
        if (adv == null) { status("ERR no LE advertiser (BT off?)"); return; }

        AdvertiseData.Builder d = new AdvertiseData.Builder()
                .setIncludeDeviceName(false).setIncludeTxPowerLevel(false);
        String name = null;
        switch (mode) {
            case "flock_uuid":   d.addServiceUuid(ParcelUuid.fromString("e8ccbb38-9532-46a8-9fe5-1814df172e6f")); break;
            case "flock_penguin": d.addManufacturerData(0x09C8, new byte[]{0x01, 0x02}); break;
            case "raven_uuid":   d.addServiceUuid(u16(0x3100)); break;
            case "axon_uuid":    d.addServiceUuid(u16(0xFE6B)); break;
            case "axon_mfr":     d.addManufacturerData(0x034D, new byte[]{0x01, 0x02}); break;
            case "axon_bwc":     d.addServiceData(u16(0xFEF0), "BWCDEVICE".getBytes(StandardCharsets.US_ASCII)); break;
            case "flock_name":   name = "Flock-TEST"; break;
            case "raven_name":   name = "Raven-TEST"; break;
            case "axon_name":    name = "Axon-TEST"; break;
            case "fleet_name":   name = "WatchGuard-TEST"; break;
            case "stop":
            case "idle":
                restoreName();
                status("stopped (" + mode + ")");
                return;
            default:
                status("ERR unknown mode " + mode);
                return;
        }

        if (name != null) {
            if (origName == null) origName = adapter.getName();
            adapter.setName(name);
            d.setIncludeDeviceName(true);
        } else {
            restoreName();
        }

        final String m = mode;
        final AdvertiseData data = d.build();
        // Give a rename a moment to land in the controller before advertising.
        ui.postDelayed(() -> start(m, data), name != null ? 700 : 0);
    }

    private void start(String mode, AdvertiseData data) {
        AdvertisingSetParameters p = new AdvertisingSetParameters.Builder()
                .setLegacyMode(true)
                .setConnectable(false)
                .setScannable(true)
                .setInterval(AdvertisingSetParameters.INTERVAL_LOW)
                .setTxPowerLevel(AdvertisingSetParameters.TX_POWER_HIGH)
                .build();
        currentCb = new AdvertisingSetCallback() {
            @Override
            public void onAdvertisingSetStarted(AdvertisingSet set, int tx, int st) {
                if (st == ADVERTISE_SUCCESS) {
                    currentSet = set;
                    status("ADVERTISING " + mode + "\ntx=" + tx + "dBm");
                } else {
                    status("ERR start " + mode + " status=" + st);
                }
            }
        };
        adv.startAdvertisingSet(p, data, new AdvertiseData.Builder().build(), null, null, currentCb);
    }

    private void stopCurrent() {
        if (adv != null && currentCb != null) {
            try { adv.stopAdvertisingSet(currentCb); } catch (Exception ignored) { }
        }
        currentCb = null;
        currentSet = null;
    }

    private void restoreName() {
        if (origName != null) {
            adapter.setName(origName);
            origName = null;
        }
    }

    @Override
    protected void onDestroy() {
        stopCurrent();
        restoreName();
        super.onDestroy();
    }
}
