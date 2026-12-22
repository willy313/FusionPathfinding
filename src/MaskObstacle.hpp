#pragma once
// Obstacles shaped by another object's collision mask: only the cells that hold solid pixels are obstacles, not the
// object's whole rectangle (a tile map, for example, has walls only where its solid tiles are). Kept up to date
// when the mask changes or the object moves (see Extension::UpdateMaskObstacles).
#include "PathMap.hpp"
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>
#include <algorithm>
#include <iterator>

namespace FlowPath
{
	// A collision mask as Fusion gives it: 1 bit per pixel, each row rowBytes long and made of 16-bit words (low byte
	// first), the leftmost pixel of a word in its top bit; a set bit is solid.
	struct MaskView
	{
		const std::uint8_t* bits = nullptr;
		int width = 0, height = 0, rowBytes = 0;
		bool Valid() const { return bits && width > 0 && height > 0 && rowBytes >= ((width + 15) / 16) * 2; }
		std::size_t Bytes() const { return (std::size_t)rowBytes * (std::size_t)height; }
	};

	// The cells of the map (indices, in increasing order) that hold at least one solid pixel of the mask, with the
	// mask's top-left pixel at (left, top) in frame pixels. A pixel counts for the cell its middle is in. Rows and
	// words with no solid pixel are skipped, and once a cell is found the rest of that cell's pixels in the row are.
	inline void MaskCells(const Map& m, const MaskView& mask, float left, float top, std::vector<int>& out)
	{
		out.clear();
		if (!mask.Valid() || m.width <= 0 || m.height <= 0 || std::isnan(left) || std::isnan(top)) return;
		std::vector<std::uint8_t> seen((std::size_t)m.width, 0); // cells found in the current row of cells
		std::vector<int> found;
		int rowCy = -1;
		auto flush = [&]() {
			std::sort(found.begin(), found.end());
			for (const int cx : found) { out.push_back(m.Index(cx, rowCy)); seen[(std::size_t)cx] = 0; }
			found.clear();
		};
		for (int y = 0; y < mask.height; ++y)
		{
			const int cy = m.CellY(top + (float)y + 0.5f);
			if (cy < 0) continue;
			if (cy >= m.height) break;
			if (cy != rowCy) { flush(); rowCy = cy; }
			const std::uint8_t* const row = mask.bits + (std::size_t)y * (std::size_t)mask.rowBytes;
			int x = 0;
			while (x < mask.width)
			{
				const int wi = x >> 4;
				std::uint32_t word = (std::uint32_t)row[wi * 2] | ((std::uint32_t)row[wi * 2 + 1] << 8);
				word &= 0xFFFFu >> (x & 15); // (the pixels before x are done)
				if (!word) { x = (wi + 1) << 4; continue; }
				int b = x & 15;
				while (!(word & (0x8000u >> b))) ++b;
				x = (wi << 4) + b;
				if (x >= mask.width) break;
				const int cx = m.CellX(left + (float)x + 0.5f);
				if (cx >= m.width) break;
				if (cx >= 0 && !seen[(std::size_t)cx]) { seen[(std::size_t)cx] = 1; found.push_back(cx); }
				// on to the first pixel of the next cell (a pixel at least)
				const double nextEdge = (double)m.originX + (double)((cx < 0 ? -1 : cx) + 1) * (double)m.cellSize;
				const double next = std::ceil(nextEdge - (double)left - 0.5);
				x = next >= (double)mask.width ? mask.width : (std::max)(x + 1, (int)(std::max)(next, 0.0));
			}
		}
		flush();
	}

	// One object added as an obstacle by its collision mask: the cells it makes obstacles now, and the mask and
	// position they were worked out from, so an unchanged object costs only a comparison.
	struct MaskObstacle
	{
		std::vector<int> cells;           // in increasing order
		std::vector<std::uint8_t> bits;   // a copy of the mask
		int width = 0, height = 0, rowBytes = 0;
		float left = 0.f, top = 0.f;
		MaskView View() const { MaskView v; v.bits = bits.data(); v.width = width; v.height = height; v.rowBytes = rowBytes; return v; }
	};

	// Brings the obstacle up to date with its mask at (left, top): the cells it no longer covers stop being obstacles
	// and the new ones become obstacles (call Map::Refresh() afterwards). Returns whether any cell changed.
	inline bool UpdateMaskObstacle(Map& m, MaskObstacle& o, const MaskView& mask, float left, float top)
	{
		if (!mask.Valid()) return false;
		const std::size_t bytes = mask.Bytes();
		if (mask.width == o.width && mask.height == o.height && mask.rowBytes == o.rowBytes && left == o.left && top == o.top &&
			o.bits.size() == bytes && std::memcmp(o.bits.data(), mask.bits, bytes) == 0)
			return false; // the same as last time
		o.bits.assign(mask.bits, mask.bits + bytes);
		o.width = mask.width; o.height = mask.height; o.rowBytes = mask.rowBytes;
		o.left = left; o.top = top;
		std::vector<int> now;
		MaskCells(m, o.View(), left, top, now);
		// the difference between the two sorted lists
		std::vector<int> gone, added;
		std::set_difference(o.cells.begin(), o.cells.end(), now.begin(), now.end(), std::back_inserter(gone));
		std::set_difference(now.begin(), now.end(), o.cells.begin(), o.cells.end(), std::back_inserter(added));
		m.AddObjectCellList(gone, -1);
		m.AddObjectCellList(added, +1);
		o.cells.swap(now);
		return !gone.empty() || !added.empty();
	}

	// Takes the obstacle's cells off the map (call Map::Refresh() afterwards).
	inline void ForgetMaskObstacle(Map& m, MaskObstacle& o)
	{
		m.AddObjectCellList(o.cells, -1);
		o.cells.clear();
	}

	// After the map was made again (another cell size): puts the obstacle back from the mask it last had.
	inline void ReapplyMaskObstacle(Map& m, MaskObstacle& o)
	{
		MaskCells(m, o.View(), o.left, o.top, o.cells);
		m.AddObjectCellList(o.cells, +1);
	}
}
