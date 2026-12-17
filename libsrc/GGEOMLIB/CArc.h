
#ifndef H_CARC
#define H_CARC

#include "CompGeomAlgorithms.h"
#include "IGeometricalObject2D.h"

namespace ggeomlib
{
	/**
	* @brief Circular arc running from a start point to an end point around a
	*        center, clockwise or counter-clockwise.
	*
	* The radius is the distance from the start point to the center. The end
	* point must be at the same distance (within the construction tolerance).
	* Start and end must be distinct, so a full circle cannot be represented.
	*
	* The arc is the set of circle points that the circle covers when moving
	* from the start point to the end point in the given direction. Its sweep is
	* in (0, 2*pi), so both minor and major arcs are supported.
	*
	* Portions of CArc::MinDistanceToSegment are adapted from Geometric Tools
	* by David Eberly (Boost Software License 1.0); see the function
	* documentation and CREDITS.md.
	*
	* @note Construction never throws. Check GetIsValid() after constructing:
	*       the other methods assume a valid arc.
	*/
	class CArc : public IGeometricalObject2D
	{
	public:
		/**
		* @brief Builds an arc from its endpoints, center and direction.
		*
		* The arc is marked invalid (GetIsValid() returns false, radius left at 0)
		* if any of these holds:
		* - the start point is closer than @p f_tol to the center (zero radius);
		* - the start and end radii differ by more than @p f_tol;
		* - the start and end points are closer than @p f_tol (zero chord).
		*
		* @param[in] f_start_pt Start point of the arc.
		* @param[in] f_end_pt   End point of the arc.
		* @param[in] f_center   Center of the supporting circle.
		* @param[in] f_cw       true if the arc runs clockwise from start to end,
		*                       false if counter-clockwise.
		* @param[in] f_tol      Absolute tolerance for the validity checks.
		*/
		CArc(const CPoint2& f_start_pt,
			 const CPoint2& f_end_pt,
			 const CPoint2& f_center,
			 const bool f_cw,
			 const double f_tol = COINC_THRESH) :
					m_start_pt(f_start_pt),
					m_end_pt(f_end_pt),
					m_center(f_center),
					m_cw(f_cw),
					m_id(-1),
					m_used(false),
					m_radius(0.0)
		{
			const double l_r_start = Distance(m_start_pt, m_center);
			const double l_r_end = Distance(m_end_pt, m_center);
			
			m_valid = true;
			if (l_r_start < f_tol)
			{
				m_valid = false;
			}
			if (std::abs(l_r_start - l_r_end) > f_tol)
			{
				m_valid = false;
			}
			if (Distance(m_start_pt, m_end_pt) < f_tol)
			{
				m_valid = false;
			}

			if (m_valid)
			{
				const CPoint2 l_p1_p2 = m_end_pt - m_start_pt;
				const CPoint2 l_arc_midpoint(m_start_pt.m_x + l_p1_p2.m_x * 0.5, m_start_pt.m_y + l_p1_p2.m_y * 0.5);
				const CPoint2 l_normal = l_p1_p2.GetPerpendicular().GetUnitVector();
				const CPoint2 l_mid_to_center = m_center - l_arc_midpoint;
				m_radius = l_r_start;
			}
		}

		/**
		* @brief Retrieves the axis-aligned bounding span of the arc.
		*
		* This method computes the minimum and maximum X and Y coordinates
		* of the arc and returns them via output parameters.
		* The resulting values define the axis-aligned bounding box (AABB)
		* enclosing the arc.
		*
		* @param f_x_min Minimum X coordinate of the arc
		* @param f_y_min Minimum Y coordinate of the arc
		* @param f_x_max Maximum X coordinate of the arc
		* @param f_y_max Maximum Y coordinate of the arc
		*/
		inline void Bounds(double& f_x_min,
						   double& f_y_min,
						   double& f_x_max,
						   double& f_y_max) const override
		{
			f_x_min = std::min(m_start_pt.m_x, m_end_pt.m_x);
			f_x_max = std::max(m_start_pt.m_x, m_end_pt.m_x);
			f_y_min = std::min(m_start_pt.m_y, m_end_pt.m_y);
			f_y_max = std::max(m_start_pt.m_y, m_end_pt.m_y);

			if (ContainsPoint(m_center + CPoint2(m_radius, 0.0)))
			{
				f_x_max = m_center.m_x + m_radius;
			}
			if (ContainsPoint(m_center + CPoint2(-m_radius, 0.0)))
			{
				f_x_min = m_center.m_x - m_radius;
			}
			if (ContainsPoint(m_center + CPoint2(0.0, m_radius)))
			{
				f_y_max = m_center.m_y + m_radius;
			}
			if (ContainsPoint(m_center + CPoint2(0.0, -m_radius)))
			{
				f_y_min = m_center.m_y - m_radius;
			}
		}

		/**
		* @brief Tests whether the arc touches or lies inside an axis-aligned
		*        rectangle. A rectangle lying strictly inside the region enclosed 
		*		 by the arc, without touching the arc itself, is not reported as 
		*		 intersecting.
		*
		* @param f_x_min Minimum X of the rectangle.
		* @param f_y_min Minimum Y of the rectangle.
		* @param f_x_max Maximum X of the rectangle.
		* @param f_y_max Maximum Y of the rectangle.
		*
		* @return true if the arc intersects the rectangle boundary or lies inside
		*         it, false otherwise.
		*/
		inline bool IntersectsWith2DBox(const double f_x_min,
										const double f_y_min,
										const double f_x_max,
										const double f_y_max) const override
		{
			double l_x_min = 0.0;
			double l_x_max = 0.0;
			double l_y_min = 0.0;
			double l_y_max = 0.0;
			Bounds(l_x_min, l_y_min, l_x_max, l_y_max);
			if (l_x_max < f_x_min ||
				l_x_min > f_x_max ||
				l_y_max < f_y_min ||
				l_y_min > f_y_max)
			{
				return false;
			}

			const CPoint2 l_ll_vert(f_x_min, f_y_min);
			const CPoint2 l_lr_vert(f_x_max, f_y_min);
			const CPoint2 l_ur_vert(f_x_max, f_y_max);
			const CPoint2 l_ul_vert(f_x_min, f_y_max);
			std::vector<CPoint2> l_intersection_pts;

			if (IntersectWithSegment(l_ll_vert, l_lr_vert, l_intersection_pts))
			{
				return true;
			}
			if (IntersectWithSegment(l_lr_vert, l_ur_vert, l_intersection_pts))
			{
				return true;
			}
			if (IntersectWithSegment(l_ur_vert, l_ul_vert, l_intersection_pts))
			{
				return true;
			}
			if (IntersectWithSegment(l_ll_vert, l_ul_vert, l_intersection_pts))
			{
				return true;
			}

			if (m_start_pt.m_x >= f_x_min && m_start_pt.m_x <= f_x_max &&
				m_start_pt.m_y >= f_y_min && m_start_pt.m_y <= f_y_max)
			{
				return true;
			}
			if (m_end_pt.m_x >= f_x_min && m_end_pt.m_x <= f_x_max &&
				m_end_pt.m_y >= f_y_min && m_end_pt.m_y <= f_y_max)
			{
				return true;
			}

			return false;
		}

		/**
		* @brief Tells whether the arc passed the constructor's validity checks.
		*
		* @return true if the arc is valid, false otherwise (see CArc::CArc).
		*/
		bool GetIsValid() const
		{
			return m_valid;
		}

		/**
		* @brief Evaluates the arc at a normalized parameter.
		*
		* The parameter is proportional to the swept angle, and therefore to the arc
		* length: 0 gives the start point, 1 the end point, 0.5 the arc midpoint.
		*
		* @param f_t Parameter in [0, 1]. Values outside are clamped.
		*
		* @return The point on the arc at parameter @p f_t.
		*/
		inline CPoint2 GetPoint(const double f_t) const
		{
			const double l_t = std::clamp(f_t, 0.0, 1.0);
			const CPoint2 l_start = m_start_pt - m_center;
			const CPoint2 l_end = m_end_pt - m_center;
			const double l_start_angle = std::atan2(l_start.m_y, l_start.m_x);
			const double l_end_angle = std::atan2(l_end.m_y, l_end.m_x);
			double l_sweep = l_end_angle - l_start_angle;
			if (m_cw)
			{
				while (l_sweep >= 0.0)
				{
					l_sweep -= 2.0 * PI_GRECO;
				}
			}
			else
			{
				while (l_sweep <= 0.0)
				{
					l_sweep += 2.0 * PI_GRECO;
				}
			}

			const double l_angle = l_start_angle + l_t * l_sweep;
			const double l_radius = l_start.Length();
			return CPoint2(m_center.m_x + l_radius * std::cos(l_angle), m_center.m_y + l_radius * std::sin(l_angle));
		}

		/**
		* @brief Approximates the arc with a polyline within a chordal tolerance.
		*
		* The arc is bisected recursively until, for every sub-arc, the distance
		* between the sub-arc midpoint and its chord midpoint (the sagitta) is at
		* most @p f_chord_err.
		*
		* @param f_chord_err Maximum allowed chordal error. Must be > 0.
		*
		* @return Polyline vertices, ordered from the start point to the end point
		*         (both included).
		*
		* @pre @p f_chord_err > 0. A non-positive value can cause unbounded
		*      recursion.
		*/
		inline std::vector<CPoint2> GetApproximationPolyline(const double f_chord_err) const
		{
			std::vector<CPoint2> l_poly;
			l_poly.emplace_back(m_start_pt);
			Approximate(0.0, 1.0, m_start_pt, m_end_pt, f_chord_err, l_poly);

			return l_poly;
		}

		/**
		* @brief Tests whether a point lies on the arc.
		*
		* The point must satisfy both conditions:
		* - its distance from the center differs from the radius by less than
		*   @p f_eps;
		* - it lies on the arc's side of the chord start->end (left for CW arcs,
		*   right for CCW arcs). The side test has no tolerance, and points on the
		*   chord line (the endpoints) are accepted.
		*
		* Because the chord line cuts the circle into exactly the two arcs between
		* start and end, the side test works for both minor and major arcs.
		*
		* @param f_pt  Point to test.
		* @param f_eps Absolute radial tolerance.
		*
		* @return true if the point is on the arc, false otherwise.
		*/
		inline bool ContainsPoint(const CPoint2& f_pt, const double f_eps = COINC_THRESH) const
		{
			const double l_dist = Distance(f_pt, m_center);
			if (fabs(l_dist - m_radius) < f_eps)
			{
				const CPoint2 l_p_start = f_pt - m_start_pt;
				const CPoint2 l_chord_vec = m_end_pt - m_start_pt;
				const double l_cross = -Cross(l_p_start, l_chord_vec);
				return m_cw ? (l_cross >= 0.0) : (l_cross <= 0.0);
			}
			return false;
		}

		/**
		* @brief Computes the intersection points between the arc and a line
		*        segment.
		*
		* The segment is first intersected with the supporting circle
		* (cgeom_algs::SegmentCircleIntersection), then the points that do not lie
		* on the arc (ContainsPoint()) are discarded.
		*
		* @param f_seg_start  First endpoint of the segment.
		* @param f_seg_end    Second endpoint of the segment.
		* @param f_inters_pts Intersection points on the arc. Results are
		*                     appended; the vector is not cleared.
		*
		* @return Number of intersection points found (0, 1 or 2).
		*/
		inline int IntersectWithSegment(const CPoint2& f_seg_start, 
									    const CPoint2& f_seg_end,
										std::vector<CPoint2>& f_inters_pts) const
		{
			CPoint2 l_int_pt_1;
			CPoint2 l_int_pt_2;
			const int l_num_inters = cgeom_algs::SegmentCircleIntersection(m_center,
																		   m_radius,
																		   f_seg_start,
																		   f_seg_end,
																		   l_int_pt_1,
																		   l_int_pt_2);
			int l_num_arc_inters = 0;
			if (l_num_inters > 0)
			{
				if (ContainsPoint(l_int_pt_1))
				{
					l_num_arc_inters++;
					f_inters_pts.push_back(l_int_pt_1);
				}
				if (l_num_inters > 1)
				{
					if (ContainsPoint(l_int_pt_2))
					{
						l_num_arc_inters++;
						f_inters_pts.push_back(l_int_pt_2);
					}
				}
			}

			return l_num_arc_inters;
		}

		/**
		* @brief Sorts points by their position along the arc, from start to end.
		*
		* Each point is keyed by its angle from the start point, measured in the
		* arc's direction and normalized to [0, 2*pi).
		*
		* @param f_points Points to sort in place. They are expected to lie
		*                 on the arc. Points off the arc are sorted by angle
		*                 anyway.
		*
		* @note A point that coincides with the start point but sits numerically
		*       just behind it gets an angle close to 2*pi and is sorted last.
		*/
		void SortPointsAlongArc(std::vector<CPoint2>& f_points) const
		{
			const double l_cx = m_center.m_x;
			const double l_cy = m_center.m_y;
			const double l_start_angle = std::atan2(m_start_pt.m_y - l_cy, m_start_pt.m_x - l_cx);
			auto GetAngle = [&](const CPoint2& p) -> double
				{
					double l_angle = std::atan2(p.m_y - l_cy, p.m_x - l_cx);
					double l_delta = l_angle - l_start_angle;
					if (m_cw)
					{
						l_delta = -l_delta;
					}
					l_delta = std::fmod(l_delta, TWO_PI_GRECO);
					if (l_delta < 0.0)
					{
						l_delta += TWO_PI_GRECO;
					}
					return l_delta;
				};

			std::sort(f_points.begin(), f_points.end(),
				[&](const CPoint2& a, const CPoint2& b)
				{
					return GetAngle(a) < GetAngle(b);
				});
		}

		/**
		* @brief Computes the intersection points between this arc and another arc.
		*
		* The two supporting circles are intersected
		* (cgeom_algs::CircleCircleIntersection), then only the points lying on both
		* arcs are kept.
		*
		* @param f_other_arc The other arc.
		* @param f_int_pts   Intersection points. The vector is cleared first,
		*                    unlike IntersectWithSegment() and MinDistanceToSegment().
		*
		* @return Number of intersection points found (0, 1 or 2).
		*
		* @note Overlapping co-circular arcs (same center and radius) are handled as
		*       cgeom_algs::CircleCircleIntersection handles coincident circles; no
		*       overlap sub-arc is reported.
		*/
		inline int IntersectWithArc(const CArc& f_other_arc, std::vector<CPoint2>& f_int_pts) const
		{
			f_int_pts.clear();

			std::vector<CPoint2> l_intersections;
			if (cgeom_algs::CircleCircleIntersection(m_center, f_other_arc.m_center, m_radius, f_other_arc.m_radius, l_intersections))
			{
				if (ContainsPoint(l_intersections.front()) && f_other_arc.ContainsPoint(l_intersections.front()))
				{
					f_int_pts.emplace_back(l_intersections.front());
				}
				if (l_intersections.size() > 1)
				{
					if (ContainsPoint(l_intersections.back()) && f_other_arc.ContainsPoint(l_intersections.back()))
					{
						f_int_pts.emplace_back(l_intersections.back());
					}
				}
			}

			return int(f_int_pts.size());
		}

		/**
		* @brief Splits the arc at a point into two consecutive arcs
		*
		* The split point is first snapped exactly onto the circle. Both sub-arcs keep
		* the center and direction of this arc: f_arc_1 runs start -> point, f_arc_2
		* runs point -> end
		*
		* @param[in]  f_pt     Split point; must lie on the arc (within COINC_THRESH)
		* @param[out] f_arc_1  First sub-arc (start -> f_pt)
		* @param[out] f_arc_2  Second sub-arc (f_pt -> end)
		*
		* @return true on success; false if f_pt is not on the arc or coincides with
		*         one of its endpoints (that would give a degenerate sub-arc)
		*         On false the output arcs are left unchanged
		*/
		inline bool SplitAtPoint(const CPoint2& f_pt, CArc& f_arc_1, CArc& f_arc_2) const
		{
			if (!ContainsPoint(f_pt))
			{
				return false;
			}

			const CPoint2 l_split_pt = m_center + m_radius * (f_pt - m_center).GetUnitVector();

			if (Distance(l_split_pt, m_start_pt) < COINC_THRESH || Distance(l_split_pt, m_end_pt) < COINC_THRESH)
			{
				return false;
			}

			const CArc l_arc_1(m_start_pt, l_split_pt, m_center, m_cw);
			const CArc l_arc_2(l_split_pt, m_end_pt, m_center, m_cw);
			f_arc_1 = l_arc_1;
			f_arc_2 = l_arc_2;

			return true;
		}

		/**
		* @brief Returns the angle swept by the arc, in degrees.
		*
		* @return Sweep angle in (0, 360).
		*
		* @see SubtendedAngleRad()
		*/
		double SubtendedAngleRad() const
		{
			const CPoint2 l_start_rad_vec = m_start_pt - m_center;
			const CPoint2 l_end_rad_vec = m_end_pt - m_center;

			const double l_angle_rad = cgeom_algs::AngleBetweenVectorsRad2D(l_start_rad_vec, l_end_rad_vec);
			if (m_cw)
			{
				return (2.0 * PI_GRECO - l_angle_rad);
			}

			return l_angle_rad;
		}

		/**
		* @brief Returns the angle swept by the arc, in degrees.
		*
		* @return Sweep angle in (0, 360).
		*
		* @see SubtendedAngleRad()
		*/
		double SubtendedAngleDeg() const
		{
			double l_angle_deg = SubtendedAngleRad();
			l_angle_deg = l_angle_deg * RAD_TO_DEG_FACTOR;
			return l_angle_deg;
		}

		/**
		* @brief Returns the length of the arc.
		*
		* @return Arc length, i.e. radius * swept angle (radians).
		*/
		double Lenght() const
		{
			return SubtendedAngleRad() * m_radius;
		}

		/**
		* @brief Computes the minimum distance between this arc and a line segment.
		*
		* A degenerate segment (f_seg_start == f_seg_end) is handled as a point by 
		* stage 2. A segment endpoint located exactly at the arc center has no defined 
		* radial projection and is ignored in stage 2.
		*
		* @param  f_seg_start   First endpoint of the segment.
		* @param  f_seg_end     Second endpoint of the segment.
		* @param  f_closest_pts Points **on the arc** achieving the minimum
		*                       distance. Results are appended; the vector is
		*                       not cleared. Contains 1 or 2 points in the
		*                       intersecting / circle-closest case, and 1 or
		*                       more (ties within COINC_THRESH) in the
		*                       endpoint case.
		*
		* @return Minimum Euclidean distance between the arc and the segment
		*         (0 if they intersect).
		*
		* @warning f_closest_pts is appended to, not cleared. Clear it before the
		*          call if you only want this query's results.
		*
		* @note Adapted from Geometric Tools (GTE) by David Eberly:
		*       - DistLine2Arc2.h:    overall structure (line vs. supporting
		*                             circle, arc containment filter, early
		*                             return, arc-endpoint fallback).
		*       - DistLine2Circle2.h: line/circle closest-point computation.
		*       https://github.com/davideberly/GeometricTools
		*
		*       Copyright (c) 1998-2026 David Eberly, Geometric Tools,
		*       Redmond WA 98052.
		*       Distributed under the Boost Software License, Version 1.0.
		*       See licenses/LICENSE_BOOST_1_0.txt or
		*       https://www.boost.org/LICENSE_1_0.txt
		*
		* @note Modifications Copyright (c) 2026 Giuseppe Venturini:
		*       - Generalized from an infinite line to a segment: line parameters
		*         restricted to [0, 1], arc endpoints measured against the
		*         segment instead of the line.
		*       - Added segment-endpoint vs. arc-interior case (radial projection
		*         of the segment endpoints onto the arc).
		*       - Ties resolved with tolerance COINC_THRESH instead of exact
		*         comparison; all tied closest points are reported, coincident
		*         projections de-duplicated.
		*       - Added guards for degenerate segments and for the clamped
		*         double root.
		*       - Inlined the line/circle query without translating to the
		*         circle's frame; the circle point is normalized in the tangent
		*         case as well.
		*       - Arc endpoints are assumed to lie on the circle (as in GTE).
		*		- Names of variables
		*/
		inline double MinDistanceToSegment(const CPoint2& f_seg_start,
										   const CPoint2& f_seg_end,
										   std::vector<CPoint2>& f_closest_pts) const
		{
			CPoint2 l_closest_1;
			double l_param_1 = 0.0;
			CPoint2 l_closest_2;
			double l_param_2 = 0.0;
			int l_closest_pts_circle_num = 0;
			double l_min_distance = 0.0;

			const CPoint2 l_delta = f_seg_start - m_center;
			const CPoint2 l_direction = (f_seg_end - f_seg_start);
			const double l_dot_dir_dir = Dot(l_direction, l_direction);
			const double dotDirDel = Dot(l_direction, l_delta);
			const double dotPerpDirDel = -Cross(l_direction, l_delta);
			double rSqr = m_radius * m_radius;
			double test = dotPerpDirDel * dotPerpDirDel - rSqr * l_dot_dir_dir;

			if (l_dot_dir_dir <= 0.0)
			{
			}
			else if (test >= 0.0)
			{

				l_param_1 = -dotDirDel / l_dot_dir_dir;
				if (l_param_1 >= 0.0 && l_param_1 <= 1.0)
				{
					l_closest_pts_circle_num = 1;
					const CPoint2 l_seg_pt = l_delta + l_param_1 * l_direction;

					l_closest_1 = l_seg_pt;
					l_closest_1.UnitizeInPlace();
					l_closest_1 = l_closest_1 * m_radius;

					const CPoint2 diff = l_seg_pt - l_closest_1;
					l_min_distance = std::sqrt(Dot(diff, diff));

					l_closest_1 = l_closest_1 + m_center;
				}
			}
			else
			{
				double a0 = Dot(l_delta, l_delta) - rSqr;
				double a1 = dotDirDel;
				double a2 = l_dot_dir_dir;
				double discr = std::max(a1 * a1 - a0 * a2, 0.0);
				double sqrtDiscr = std::sqrt(discr);

				double temp = -dotDirDel + (dotDirDel > 0.0 ? -sqrtDiscr : sqrtDiscr);
				if (temp != 0.0)
				{
					l_param_1 = temp / l_dot_dir_dir;
					l_param_2 = a0 / temp;
				}
				if (l_param_1 > l_param_2)
				{
					std::swap(l_param_1, l_param_2);
				}

				if (l_param_1 >= 0.0 && l_param_1 <= 1.0)
				{
					l_closest_1 = f_seg_start + l_param_1 * l_direction;
					l_closest_pts_circle_num = 1;
				}
				if (l_param_2 >= 0.0 && l_param_2 <= 1.0 && l_param_2 > l_param_1)
				{
					if (l_closest_pts_circle_num == 0)
					{
						l_closest_1 = f_seg_start + l_param_2 * l_direction;
					}
					else
					{
						l_closest_2 = f_seg_start + l_param_2 * l_direction;
					}
					l_closest_pts_circle_num += 1;
				}
				l_min_distance = 0.0;
			}

			int l_closest_pts_arc_num = 0;
			if (l_closest_pts_circle_num >= 1)
			{
				if (ContainsPoint(l_closest_1))
				{
					l_closest_pts_arc_num += 1;
					f_closest_pts.emplace_back(l_closest_1);
				}
			}
			if (l_closest_pts_circle_num == 2)
			{
				if (ContainsPoint(l_closest_2))
				{
					l_closest_pts_arc_num += 1;
					f_closest_pts.emplace_back(l_closest_2);
				}
			}

			if (l_closest_pts_arc_num > 0)
			{
				return l_min_distance;
			}

			const double l_dist_to_start = std::sqrt(cgeom_algs::PointSegmentDistanceSQIncludingProjectionOutside(f_seg_start, f_seg_end, m_start_pt));
			const double l_dist_to_end = std::sqrt(cgeom_algs::PointSegmentDistanceSQIncludingProjectionOutside(f_seg_start, f_seg_end, m_end_pt));

			const double l_coinc_sq = COINC_THRESH * COINC_THRESH;
			double l_dist_seg_start = std::numeric_limits<double>::max();
			CPoint2 l_proj_seg_start;
			const double l_len_seg_start = std::sqrt(Dot(l_delta, l_delta));
			if (l_len_seg_start > 0.0)
			{
				l_proj_seg_start = m_center + (m_radius / l_len_seg_start) * l_delta;
				const CPoint2 l_d_s = l_proj_seg_start - m_start_pt;
				const CPoint2 l_d_e = l_proj_seg_start - m_end_pt;
				if (ContainsPoint(l_proj_seg_start) && Dot(l_d_s, l_d_s) > l_coinc_sq && Dot(l_d_e, l_d_e) > l_coinc_sq)
				{
					l_dist_seg_start = fabs(l_len_seg_start - m_radius);
				}
			}

			double l_dist_seg_end = std::numeric_limits<double>::max();
			CPoint2 l_proj_seg_end;
			const CPoint2 l_delta_end = f_seg_end - m_center;
			const double l_len_seg_end = std::sqrt(Dot(l_delta_end, l_delta_end));
			if (l_len_seg_end > 0.0)
			{
				l_proj_seg_end = m_center + (m_radius / l_len_seg_end) * l_delta_end;
				const CPoint2 l_d_s = l_proj_seg_end - m_start_pt;
				const CPoint2 l_d_e = l_proj_seg_end - m_end_pt;
				if (ContainsPoint(l_proj_seg_end) && Dot(l_d_s, l_d_s) > l_coinc_sq && Dot(l_d_e, l_d_e) > l_coinc_sq)
				{
					l_dist_seg_end = fabs(l_len_seg_end - m_radius);
				}
			}

			l_min_distance = std::min(std::min(l_dist_to_start, l_dist_to_end), std::min(l_dist_seg_start, l_dist_seg_end));

			if (l_dist_to_start - l_min_distance < COINC_THRESH)
			{
				f_closest_pts.emplace_back(m_start_pt);
			}
			if (l_dist_to_end - l_min_distance < COINC_THRESH)
			{
				f_closest_pts.emplace_back(m_end_pt);
			}
			const bool l_use_proj_seg_start = (l_dist_seg_start - l_min_distance < COINC_THRESH);
			if (l_use_proj_seg_start)
			{
				f_closest_pts.emplace_back(l_proj_seg_start);
			}
			if (l_dist_seg_end - l_min_distance < COINC_THRESH)
			{
				const CPoint2 l_d = l_proj_seg_end - l_proj_seg_start;
				if (!l_use_proj_seg_start || Dot(l_d, l_d) > l_coinc_sq)
				{
					f_closest_pts.emplace_back(l_proj_seg_end);
				}
			}

			return l_min_distance;
		}

		/**
		* @brief Returns the start point of the arc
		*/
		const CPoint2& GetStartPt() const
		{
			return m_start_pt;
		}
		/**
		* @brief Returns the end point of the arc
		*/
		const CPoint2& GetEndPt() const
		{
			return m_end_pt;
		}
		/**
		* @brief Returns the center of the arc
		*/
		const CPoint2& GetCenter() const
		{
			return m_center;
		}
		/**
		* @brief Returns true if the arc runs clockwise from start to end
		*/
		bool GetIsCW() const
		{
			return m_cw;
		}


	private:
		/**
		* @brief Recursive step of GetApproximationPolyline().
		*
		* Bisects the sub-arc [@p f_t0, @p f_t1] until its sagitta is at most
		* @p f_max_error, then appends the sub-arc end point. The sub-arc start
		* point is expected to be already in @p f_points.
		*
		* @param f_t0        Start parameter of the sub-arc.
		* @param f_t1        End parameter of the sub-arc.
		* @param f_p0        Arc point at @p f_t0.
		* @param f_p1        Arc point at @p f_t1.
		* @param f_max_error Maximum allowed sagitta.
		* @param f_points    Polyline being built. Points are appended.
		*/
		inline void Approximate(const double f_t0,
							    const double f_t1,
							    const CPoint2& f_p0,
							    const CPoint2& f_p1,
							    const double f_max_error,
							    std::vector<CPoint2>& f_points) const
		{
			const double l_tm = (f_t0 + f_t1) * 0.5;
			const CPoint2 l_pm = GetPoint(l_tm);
			const CPoint2 l_chord_mid((f_p0.m_x + f_p1.m_x) * 0.5, (f_p0.m_y + f_p1.m_y) * 0.5);
			const double l_error = Distance(l_pm, l_chord_mid);
			if (l_error <= f_max_error)
			{
				f_points.push_back(f_p1);
				return;
			}

			Approximate(f_t0, l_tm, f_p0, l_pm, f_max_error, f_points);
			Approximate(l_tm, f_t1, l_pm, f_p1, f_max_error, f_points);
		}

		/**
		* @brief Start point of the arc.
		*/
		CPoint2 m_start_pt;
		/**
		* @brief End point of the arc.
		*/
		CPoint2 m_end_pt;
		/**
		* @brief Center of the supporting circle.
		*/
		CPoint2 m_center;

		/**
		* @brief Direction of travel: true if the arc runs clockwise from start to
		*        end, false if counter-clockwise.
		*/
		bool m_cw;
		/**
		* @brief Radius of the supporting circle (distance from the start point to
		*        the center). 0 if the arc is invalid.
		*/
		double m_radius;

		/**
		* @brief Caller-defined identifier. -1 if unset.
		*/
		int m_id;
		/**
		* @brief Caller-defined "already processed" flag, for use by external
		*        algorithms. false by default.
		*/
		bool m_used;
		/**
		* @brief Result of the constructor's validity checks (see CArc::CArc).
		*/
		bool m_valid;
	};
}

#endif H_CARC