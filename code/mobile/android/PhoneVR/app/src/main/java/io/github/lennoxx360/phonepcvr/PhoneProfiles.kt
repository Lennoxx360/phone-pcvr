/* (C)2026 */
package io.github.lennoxx360.phonepcvr

import android.os.Build

/**
 * Where the tracking camera sits on each known phone, so 6DoF knows the camera's offset from the
 * head centre. Unknown phones use the Galaxy S24 Ultra values (the calibrated reference).
 *
 * All sizes in millimetres, phone held in portrait and seen from the back:
 * - height / width / thickness: the phone's body.
 * - camFromTop / camFromLeft: centre of the main rear lens (the one ARCore uses) from the top edge
 *   and from the left edge.
 *
 * In the headset the phone lies in landscape with its top on the wearer's left, so "from top"
 * becomes left/right and "from left" becomes up/down.
 */
object PhoneProfiles {
    data class Phone(
        val name: String,
        val height: Float,
        val width: Float,
        val thickness: Float,
        val camFromTop: Float,
        val camFromLeft: Float,
    )

    // Reference: tools/calibrate_pivot.py measured this phone in a Gear VR shell.
    private val S24_ULTRA = Phone("Galaxy S24 Ultra", 162.3f, 79.0f, 8.6f, 35.0f, 18.0f)

    // Body from Google's spec sheet (152.1 x 72.7 x 8.9 mm). Lens position estimated from
    // product photos: main lens is the outer one in the camera bar. Measure to refine.
    private val PIXEL_8A = Phone("Pixel 8a", 152.1f, 72.7f, 8.9f, 17.0f, 14.0f)

    // Build.MODEL prefix -> phone. Samsung models carry a region suffix (SM-S928B, SM-S928U...).
    private val BY_MODEL =
        listOf(
            "SM-S928" to S24_ULTRA,
            "Pixel 8a" to PIXEL_8A,
        )

    // The S24 Ultra's calibrated camera-in-head offset (metres, x right, y up, -z forward).
    // Kept exact so the reference phone behaves as before.
    private val S24_CALIBRATED = floatArrayOf(-0.045f, 0.030f, -0.057f)

    fun current(): Phone? =
        BY_MODEL.firstOrNull { (prefix, _) -> Build.MODEL.startsWith(prefix, ignoreCase = true) }
            ?.second

    /** Camera position relative to the head centre, metres (x right, y up, -z forward). */
    @JvmStatic fun cameraInHead(): FloatArray = cameraInHead(current() ?: S24_ULTRA)

    @JvmStatic
    fun currentName(): String = current()?.name ?: "unknown (${Build.MODEL}), using S24 Ultra"

    fun cameraInHead(p: Phone): FloatArray {
        // Shell part (lens/eye distances, how the phone sits) = calibration minus the S24's own
        // camera position, so only the phone-specific part changes between phones.
        val ref = onPhone(S24_ULTRA)
        val mine = onPhone(p)
        return FloatArray(3) { S24_CALIBRATED[it] - ref[it] + mine[it] }
    }

    // Lens position relative to the screen centre in head axes, metres. The screen sits in front
    // of the lenses, the lens on the back is one phone-thickness further forward.
    private fun onPhone(p: Phone) =
        floatArrayOf(
            -(p.height / 2 - p.camFromTop) / 1000f, // top edge on the wearer's left
            (p.width / 2 - p.camFromLeft) / 1000f, // left edge (seen from the back) at the top
            -p.thickness / 1000f,
        )
}
