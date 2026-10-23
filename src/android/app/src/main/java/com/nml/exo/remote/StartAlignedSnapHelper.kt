package com.nml.exo.remote

import android.view.View
import androidx.recyclerview.widget.LinearLayoutManager
import androidx.recyclerview.widget.LinearSnapHelper
import androidx.recyclerview.widget.RecyclerView

/** Snaps the leading card to the carousel's leading edge instead of centering it. */
class StartAlignedSnapHelper : LinearSnapHelper() {
    override fun calculateDistanceToFinalSnap(
        layoutManager: RecyclerView.LayoutManager,
        targetView: View
    ): IntArray? {
        val linear = layoutManager as? LinearLayoutManager
            ?: return super.calculateDistanceToFinalSnap(layoutManager, targetView)
        return intArrayOf(targetView.left - linear.paddingLeft, 0)
    }

    override fun findSnapView(layoutManager: RecyclerView.LayoutManager): View? {
        val linear = layoutManager as? LinearLayoutManager
            ?: return super.findSnapView(layoutManager)
        val first = linear.findFirstVisibleItemPosition()
        return if (first == RecyclerView.NO_POSITION) null else linear.findViewByPosition(first)
    }
}
