package com.nml.exo.remote

import android.view.LayoutInflater
import android.view.View
import android.view.ViewGroup
import android.widget.ImageView
import android.widget.TextView
import androidx.recyclerview.widget.RecyclerView
import com.google.android.material.card.MaterialCardView

data class HomeCarouselCard(
    val label: String,
    val imageRes: Int,
    val description: String
)

/**
 * An effectively infinite adapter. The landing carousel uses modulo indexing
 * so the four tools continue seamlessly in either swipe direction.
 */
class HomeCarouselAdapter(
    private val cards: List<HomeCarouselCard>,
    private val onCardClicked: (Int) -> Unit
) : RecyclerView.Adapter<HomeCarouselAdapter.CardHolder>() {

    companion object {
        private const val VIRTUAL_ITEM_COUNT = Int.MAX_VALUE
        private const val CARD_WIDTH_FRACTION = 0.31f
        private const val CARD_GAP_DP = 10
    }

    init {
        require(cards.isNotEmpty()) { "The home carousel needs at least one card" }
    }

    val initialPosition: Int
        get() {
            val midpoint = VIRTUAL_ITEM_COUNT / 2
            return midpoint - midpoint % cards.size
        }

    override fun getItemCount(): Int = VIRTUAL_ITEM_COUNT

    override fun onCreateViewHolder(parent: ViewGroup, viewType: Int): CardHolder {
        val view = LayoutInflater.from(parent.context)
            .inflate(R.layout.item_home_carousel, parent, false)
        val availableWidth = if (parent.width > 0) parent.width else
            parent.resources.displayMetrics.widthPixels
        val cardWidth = (availableWidth * CARD_WIDTH_FRACTION).toInt()
        view.layoutParams = RecyclerView.LayoutParams(
            cardWidth,
            ViewGroup.LayoutParams.MATCH_PARENT
        ).apply {
            marginEnd = (CARD_GAP_DP * parent.resources.displayMetrics.density).toInt()
        }
        return CardHolder(view)
    }

    override fun onBindViewHolder(holder: CardHolder, position: Int) {
        val index = Math.floorMod(position, cards.size)
        val card = cards[index]
        holder.bind(card) { onCardClicked(index) }
    }

    class CardHolder(view: View) : RecyclerView.ViewHolder(view) {
        private val card = view.findViewById<MaterialCardView>(R.id.home_card)
        private val image = view.findViewById<ImageView>(R.id.home_card_image)
        private val label = view.findViewById<TextView>(R.id.home_card_label)

        fun bind(item: HomeCarouselCard, onClick: () -> Unit) {
            image.setImageResource(item.imageRes)
            image.contentDescription = item.description
            label.text = item.label
            card.contentDescription = item.description
            card.setOnClickListener { onClick() }
        }
    }
}
