
#ifndef H_IGEOM_OBJ2D
#define H_IGEOM_OBJ2D

namespace ggeomlib
{
	/**
	* @brief Interface for 2D geometrical objects that can be stored in spatial
	*        structures such as CUniformGrid2D.
	*
	* Implementations provide their axis-aligned bounding box and an
	* intersection test with an axis-aligned box. Spatial structures use the
	* bounding box to find candidate cells quickly, and the box test to decide
	* whether the object actually intersects each candidate cell.
	*/
	class IGeometricalObject2D
	{
	public:

		/**
		* @brief Default constructor.
		*
		* Initializes the geometrical object with a default identifier and
		* marks it as not yet processed.
		*/
		IGeometricalObject2D()
			: m_id(-1),
			m_used(false)
		{

		}

		/** @brief Virtual destructor, for deletion through a base pointer. */
		virtual ~IGeometricalObject2D() = default;

		/**
		* @brief Returns the axis-aligned bounding box of the object.
		*
		* @param[out] f_x_min Minimum X of the object.
		* @param[out] f_y_min Minimum Y of the object.
		* @param[out] f_x_max Maximum X of the object.
		* @param[out] f_y_max Maximum Y of the object.
		*
		* Implementations must return finite values with f_x_min <= f_x_max and
		* f_y_min <= f_y_max (degenerate boxes, e.g. for a point, are allowed).
		* The box must contain the whole object; it does not need to be tight,
		* but a tight box gives fewer candidate cells.
		*/
		virtual void Bounds(double& f_x_min, double& f_y_min, double& f_x_max, double& f_y_max) const = 0;

		/**
		* @brief Tests whether the object intersects an axis-aligned box.
		*
		* The box is closed: an object touching its boundary intersects it.
		*
		* @param f_x_min Minimum X of the box.
		* @param f_y_min Minimum Y of the box.
		* @param f_x_max Maximum X of the box.
		* @param f_y_max Maximum Y of the box (with f_x_min <= f_x_max and
		*                f_y_min <= f_y_max).
		*
		* @return true if the object and the box share at least one point.
		*
		* Implementations should be exact. A conservative test (returning true
		* for some boxes the object does not touch) is also acceptable: spatial
		* structures then store the object in a few extra cells, which costs
		* performance but not correctness. Returning false for a box the object
		* does touch is not acceptable: the object would be missing from that
		* cell.
		*/
		virtual bool IntersectsWith2DBox(const double f_x_min, const double f_y_min, const double f_x_max, const double f_y_max) const = 0;
	
		/**
		* @brief Assigns an ID to the geometrical object.
		*
		* @param f_id The ID to be assigned to the object.
		*/
		inline void SetID(const int f_id)
		{
			m_id = f_id;
		}

		/**
		* @brief Gets the ID of the geometrical object.
		*
		* @return The object's ID.
		*/
		inline int GetID() const
		{
			return m_id;
		}

		/**
		* @brief Sets the used flag.
		*
		* @param f_used The processing status to assign to the object.
		*/
		inline void SetUsed(const bool f_used)
		{
			m_used = f_used;
		}

		/**
		* @brief Gets the used flag.
		*
		* @return True if the object has been processed, false otherwise.
		*/
		inline bool GetUsed() const
		{
			return m_used;
		}

	protected:
		/**
		* @brief An id that can be assigned to the ojbect
		*/
		int m_id;
		/**
		* @brief Flag to be used to signal this object has been processed (can be used for different algorithms)
		*/
		bool m_used;
	};
}

#endif