#pragma once
// Geometry of Fusion objects used by pathfinding (DarkEdif's functions, the same on every runtime).
#include <cmath>
#include <algorithm>

// Bounding rectangle of an object in frame coordinates: where it is drawn if the runtime can tell (which takes
// scaling and turning into account), otherwise its image placed by its hotspot.
inline bool ObjectRect(RunHeader* rhPtr, HeaderObject* ho, float& left, float& top, float& right, float& bottom)
{
	left = (float)(ho->get_X() - ho->get_ImgXSpot());
	top = (float)(ho->get_Y() - ho->get_ImgYSpot());
	right = left + (float)ho->get_ImgWidth();
	bottom = top + (float)ho->get_ImgHeight();
	FusionRuntime::DisplayRect(rhPtr, ho, left, top, right, bottom);
	return right > left && bottom > top;
}

// Radius pathfinding uses for an object: the distance from its hotspot to the farthest corner of its image,
// so the whole body fits wherever the hotspot goes.
inline float RadiusOfHeader(HeaderObject* ho)
{
	const float w = (float)ho->get_ImgWidth(), h = (float)ho->get_ImgHeight();
	const float xs = (float)ho->get_ImgXSpot(), ys = (float)ho->get_ImgYSpot();
	const float dx = (std::max)(xs, w - xs), dy = (std::max)(ys, h - ys);
	return (w > 0.f && h > 0.f) ? std::sqrt(dx * dx + dy * dy) : 0.f;
}

// Pathfinding radius with the "size percent" setting applied (100 = the object's own size).
inline float PathRadius(HeaderObject* ho, int percent)
{
	return RadiusOfHeader(ho) * (float)(std::max)(percent, 1) / 100.f;
}

// The largest circle around the hotspot that fits inside the object's image: the default personal space.
inline float InscribedRadius(HeaderObject* ho)
{
	const float w = (float)ho->get_ImgWidth(), h = (float)ho->get_ImgHeight();
	const float xs = (float)ho->get_ImgXSpot(), ys = (float)ho->get_ImgYSpot();
	if (w <= 0.f || h <= 0.f) return 8.f;
	return (std::max)(1.f, (std::min)((std::min)(xs, w - xs), (std::min)(ys, h - ys)));
}
