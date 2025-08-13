package com.huawei.arengine.demos.measure

import com.huawei.hiar.ARPose
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

/**
 * 基于华为AR Engine的测量
 * 支持长度、面积、体积、角度等多种测量功能
 */
object MeasurementUtil {
    /**
     * Calculate the distance between two pose points in meters.
     */
    fun calculateLength(start: ARPose, end: ARPose): Float {
        val dx = end.tx() - start.tx()
        val dy = end.ty() - start.ty()
        val dz = end.tz() - start.tz()
        return sqrt(dx * dx + dy * dy + dz * dz)
    }

    /**
     * Calculate area of a polygon composed of poses on the same plane.
     * Points should be provided in either clockwise or counterclockwise order.
     */
    fun calculateArea(points: List<ARPose>): Float {
        if (points.size < 3) {
            return 0f
        }
        val base = points[0]
        val xAxis = floatArrayOf(
            points[1].tx() - base.tx(),
            points[1].ty() - base.ty(),
            points[1].tz() - base.tz()
        )
        val normal = cross(
            xAxis,
            floatArrayOf(
                points[2].tx() - base.tx(),
                points[2].ty() - base.ty(),
                points[2].tz() - base.tz()
            )
        )
        val normAxis = normalize(normal)
        val yAxis = cross(normAxis, xAxis)
        val coords = ArrayList<Pair<Float, Float>>()
        for (p in points) {
            val v = floatArrayOf(p.tx() - base.tx(), p.ty() - base.ty(), p.tz() - base.tz())
            coords.add(Pair(dot(v, xAxis), dot(v, yAxis)))
        }
        var area = 0f
        for (i in coords.indices) {
            val j = (i + 1) % coords.size
            area += coords[i].first * coords[j].second - coords[j].first * coords[i].second
        }
        return abs(area) / 2f
    }

    /**
     * Calculate volume of an axis aligned box defined by two poses.
     */
    fun calculateVolume(minPose: ARPose, maxPose: ARPose): Float {
        val dx = abs(maxPose.tx() - minPose.tx())
        val dy = abs(maxPose.ty() - minPose.ty())
        val dz = abs(maxPose.tz() - minPose.tz())
        return dx * dy * dz
    }

    /**
     * Calculate the angle in degrees between two vectors.
     */
    fun calculateAngle(vec1: FloatArray, vec2: FloatArray): Float {
        val n1 = normalize(vec1)
        val n2 = normalize(vec2)
        val dotVal = dot(n1, n2).coerceIn(-1f, 1f)
        return Math.toDegrees(acos(dotVal.toDouble())).toFloat()
    }

    private fun cross(a: FloatArray, b: FloatArray): FloatArray {
        return floatArrayOf(
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]
        )
    }

    private fun dot(a: FloatArray, b: FloatArray): Float {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }

    private fun normalize(v: FloatArray): FloatArray {
        val len = sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
        if (len == 0f) return floatArrayOf(0f, 0f, 0f)
        return floatArrayOf(v[0] / len, v[1] / len, v[2] / len)
    }
}
