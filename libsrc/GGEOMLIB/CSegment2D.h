
#ifndef H_SEGMENT_2D
#define H_SEGMENT_2D

#pragma once

#include "CPoint2.h"
#include "IGeometricalObject2D.h"
#include "CompGeomAlgorithms.h"

#include <algorithm>

namespace ggeomlib
{
	/**
	* @class CSegment2D
	* @brief Represents a 2D line segment defined by a start and end point.
	*/
	class CSegment2D : public IGeometricalObject2D
	{
	public:
		/**
		* @brief Default constructor. Initializes an empty segment.
		*/
		CSegment2D()
		{

		}

		/**
		* @brief Constructs a segment with given start and end points.
		* @param f_start_pt The start point of the segment.
		* @param f_end_pt The end point of the segment.
		*/
		CSegment2D(const CPoint2& f_start_pt,
				   const CPoint2& f_end_pt):
						m_start_pt(f_start_pt),
						m_end_pt(f_end_pt)
		{

		}

		/**
		* @brief Retrieves the axis-aligned bounding span of the segment.
		*
		* This method computes the minimum and maximum X and Y coordinates
		* of the segment and returns them via output parameters.
		* The resulting values define the axis-aligned bounding box (AABB)
		* enclosing the segment.
		*
		* @param f_x_min Minimum X coordinate of the segment.
		* @param f_y_min Minimum Y coordinate of the segment.
		* @param f_x_max Maximum X coordinate of the segment.
		* @param f_y_max Maximum Y coordinate of the segment.
		*/
		inline void Bounds(double& f_x_min, 
						   double& f_y_min, 
						   double& f_x_max, 
						   double& f_y_max) const override
		{
			f_x_max = GetXMax();
			f_x_min = GetXMin();
			f_y_max = GetYMax();
			f_y_min = GetYMin();
		}

		inline bool IntersectsWith2DBox(const double f_x_min,
										const double f_y_min,
										const double f_x_max,
										const double f_y_max) const override
		{
			return cgeom_algs::Segment2DBoxIntersection(m_start_pt, m_end_pt, f_x_min, f_x_max, f_y_min, f_y_max);
		}

		/**
		* @brief Sets the start point of the segment.
		* @param f_start_pt The new start point.
		*/
		inline void SetStartPt(const CPoint2& f_start_pt)
		{
			m_start_pt = f_start_pt;
		}

		/**
		* @brief Gets the start point of the segment.
		* @return The start point.
		*/
		inline CPoint2 GetStartPt() const
		{
			return m_start_pt;
		}

		/**
		* @brief Sets the end point of the segment.
		* @param f_end_pt The new end point.
		*/
		inline void SetEndPt(const CPoint2& f_end_pt)
		{
			m_end_pt = f_end_pt;
		}

		/**
		* @brief Gets the end point of the segment.
		* @return The end point.
		*/
		inline CPoint2 GetEndPt() const 
		{
			return m_end_pt;
		}

		/**
		* @brief Computes the Euclidean length of the segment.
		*
		* The length is calculated as the distance between the start
		* and end points.
		*
		* @return The segment length.
		*/
		inline double Length() const
		{
			return Distance(m_start_pt, m_end_pt);
		}

		/**
		* @brief Checks whether this segment and another segment are collinear.
		*
		* Determines whether both endpoints of the other segment lie on the
		* infinite line defined by this segment, using cross products and a
		* configurable tolerance.
		*
		* @param f_other_seg The segment to check for collinearity.
		* @param f_thresh Tolerance threshold for the cross product comparisons.
		*                 Defaults to COINC_THRESH.
		*
		* @return true if both segments are collinear within the specified
		*         tolerance, false otherwise.
		*/
		inline bool IsCollinear(const CSegment2D& f_other_seg, const double f_thresh = COINC_THRESH)
		{
			CPoint2 l_ab = m_end_pt - m_start_pt;
			CPoint2 l_ac = f_other_seg.GetStartPt() - m_start_pt;
			CPoint2 l_ad = f_other_seg.GetEndPt() - m_start_pt;

			return std::abs(Cross(l_ab, l_ac)) < f_thresh && std::abs(Cross(l_ab, l_ad)) < f_thresh;
		}

		struct TSegmentOverlap
		{
			bool m_same_direction = false;
			bool m_has_overlap = false;
			CPoint2 m_overlap_start;
			CPoint2 m_overlap_end;
			std::vector<std::pair<CPoint2, CPoint2>> m_remaining_1;
			std::vector<std::pair<CPoint2, CPoint2>> m_remaining_2;
		};

		TSegmentOverlap CalculateOverlap(const CSegment2D& f_other_seg) const
		{
			TSegmentOverlap l_result{};

			const CPoint2& l_start_1 = m_start_pt;
			const CPoint2& l_end_1 = m_end_pt;
			const CPoint2& l_start_2 = f_other_seg.GetStartPt();
			const CPoint2& l_end_2 = f_other_seg.GetEndPt();

			CPoint2 l_dir_1 = l_end_1 - l_start_1;
			CPoint2 l_dir_2 = l_end_2 - l_start_2;

			double l_len1 = Length();
			double l_len2 = f_other_seg.Length();

			if (l_len1 == 0.0 || l_len2 == 0.0)
			{
				return l_result;
			}

			l_result.m_same_direction = Dot(l_dir_1, l_dir_2) > 0.0;

			CPoint2 l_dir = l_dir_1 / l_len1;

			double l_c = Dot(l_start_2 - l_start_1, l_dir);
			double l_d = Dot(l_end_2 - l_start_1, l_dir);

			double l_s2 = std::min(l_c, l_d);
			double l_e2 = std::max(l_c, l_d);

			double l_overlap_start = std::max(0.0, l_s2);
			double l_overlap_end = std::min(l_len1, l_e2);

			l_result.m_has_overlap = l_overlap_start < l_overlap_end;

			if (!l_result.m_has_overlap)
			{
				l_result.m_remaining_1.emplace_back(l_start_1, l_end_1);
				l_result.m_remaining_2.emplace_back(l_start_2, l_end_2);

				return l_result;
			}

			l_result.m_overlap_start = l_start_1 + l_dir * l_overlap_start;
			l_result.m_overlap_end = l_start_1 + l_dir * l_overlap_end;

			if (l_overlap_start > 0.0)
			{
				l_result.m_remaining_1.emplace_back(l_start_1, l_result.m_overlap_start);
			}
			if (l_overlap_end < l_len1)
			{
				l_result.m_remaining_1.emplace_back(l_result.m_overlap_end, l_end_1);
			}

			if (l_c < l_d)
			{
				if (l_s2 < l_overlap_start)
				{
					l_result.m_remaining_2.emplace_back(l_start_2, l_result.m_overlap_start);
				}
				if (l_e2 > l_overlap_end)
				{
					l_result.m_remaining_2.emplace_back(l_result.m_overlap_end, l_end_2);
				}
			}
			else
			{
				if (l_e2 > l_overlap_end)
				{
					l_result.m_remaining_2.emplace_back(l_start_2, l_result.m_overlap_end);
				}
				if (l_s2 < l_overlap_start)
				{
					l_result.m_remaining_2.emplace_back(l_result.m_overlap_start, l_end_2);
				}
			}

			return l_result;
		}


	private:

		/**
		* @brief Returns the minimum X of the segment
		*/
		inline double GetXMin() const
		{
			return std::min(m_start_pt.m_x, m_end_pt.m_x);
		}
		/**
		* @brief Returns the maximum X of the segment
		*/
		inline double GetXMax() const
		{
			return std::max(m_start_pt.m_x, m_end_pt.m_x);
		}
		/**
		* @brief Returns the minimum Y of the segment
		*/
		inline double GetYMin() const
		{
			return std::min(m_start_pt.m_y, m_end_pt.m_y);
		}
		/**
		* @brief Returns the maximum Y of the segment
		*/
		inline double GetYMax() const
		{
			return std::max(m_start_pt.m_y, m_end_pt.m_y);
		}

		/**
		* The start point of the segment.
		*/
		CPoint2 m_start_pt;
		/**
		* The end point of the segment.
		*/
		CPoint2 m_end_pt;
	};
}

#endif
