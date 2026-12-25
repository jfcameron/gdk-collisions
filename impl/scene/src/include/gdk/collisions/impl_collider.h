// © Joseph Cameron - MIT License

#ifndef GDK_COLLISIONS_IMPL_COLLISION_COLLIDER_H
#define GDK_COLLISIONS_IMPL_COLLISION_COLLIDER_H

#include <gdk/collisions/collider.h>
#include <gdk/collisions/response_handler.h>
#include <gdk/collisions/kernels/tables.h>
#include <gdk/collisions/scene_policy.h>
#include <gdk/collisions/impl_shape.h>
#include <gdk/collisions/impl_collision_types.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace gdk::collisions {
    class impl_mover_index;

    /// \brief state and behaviour common to every collider implementation.
    class impl_collider : public virtual collider {
    public:
        virtual ~impl_collider() = default;

        /// \brief the collider's identity within its scene
        [[nodiscard]] collider_id_type id() const;

        /// \brief the collider's geometry, in its own frame
        [[nodiscard]] const std::vector<part_record> &parts() const;

        //! the mesh its mesh parts refer to, or null
        [[nodiscard]] virtual mesh_data_ptr_type surface_mesh() const { return nullptr; }

        //! the terrain its heightfield parts refer to, or null
        [[nodiscard]] virtual heightfield_data_ptr_type surface_heightfield() const { return nullptr; }

        [[nodiscard]] virtual matrix4x4_type transform() const override;
        [[nodiscard]] virtual vector3_type velocity() const override;
        virtual floating_point_type inverse_overlap_weight() const override;
        virtual void add_velocity(const vector3_type &aVelocity) override;
        virtual void set_inverse_overlap_weight(const floating_point_type aInverseOverlapWeight) override;
        virtual void set_position(const vector3_type &aPos) override;
        virtual void set_velocity(const vector3_type &aVelocity) override;
        virtual void set_kinematic(const bool aKinematic) override;
        [[nodiscard]] virtual bool is_kinematic() const override;
        [[nodiscard]] virtual vector3_type resolved_velocity() const override;
        [[nodiscard]] virtual quaternion_type rotation() const override;
        virtual void set_rotation(const quaternion_type &aRotation) override;
        virtual void add_rotation(const quaternion_type &aRotation) override;

        virtual void add_angular_velocity(const vector3_type &aAngularVelocity) override;
        virtual void set_angular_velocity(const vector3_type &aAngularVelocity) override;
        [[nodiscard]] virtual vector3_type angular_velocity() const override;

        virtual void set_collision_layers(const collision_layers_type aOn, const collision_layers_type aCollidesWith) override;
        [[nodiscard]] virtual collision_layers_type collision_layers() const override;
        [[nodiscard]] virtual collision_layers_type collides_with() const override;

        /// \brief turn by the angular velocity over aDeltaTime.
        void integrate_angular_velocity(const delta_time_type aDeltaTime);

        /// \brief zero the angular velocity
        void clear_angular_velocity();

        /// \brief the share of a separation this body absorbs.
        [[nodiscard]] floating_point_type displacement_share() const;

        /// \brief ask this collider's response handler for its velocity delta after resolution.
        [[nodiscard]] vector3_type respond_to_collision_resolution(
            const contact_context &aContact);

        /// \brief sets the collider's velocity to zero
        void clear_velocity();

        /// \brief directly set the collider's transform matrix
        void set_transform(const matrix4x4_type &);

        /// \brief get the position of the collider within its scene
        [[nodiscard]] vector3_type position() const;

        /// \brief where the collider stands, in the world
        [[nodiscard]] bounds world_bounds() const;

        /// \brief tell aIndex, as its row aRow, whenever the collider's bounds may have changed
        void be_watched_by(std::shared_ptr<impl_mover_index> aIndex, const std::uint32_t aRow);

        /// \brief the index has looked at the bounds, and is to be told of the next change
        void bounds_seen();

    protected:
        impl_collider(const scene_policy &, const response_handler &,
            const floating_point_type, const collider_id_type, const part_record &);

        impl_collider(const scene_policy &, const response_handler &,
            const floating_point_type, const collider_id_type);

        std::vector<part_record> m_Parts;

        [[nodiscard]] part_record &primary_part() { return m_Parts.front(); }
        [[nodiscard]] const part_record &primary_part() const { return m_Parts.front(); }

        //! call after every change to where the collider stands or to its geometry
        void bounds_changed();

    private:
        response_handler m_ResponseHandler;
        const floating_point_type m_MinSweptSpeed;
        const collider_id_type m_Id;
        matrix4x4_type m_Transform;

        quaternion_type m_Rotation = quaternion_type::identity;
        vector3_type m_Velocity;
        vector3_type m_AngularVelocity;
        floating_point_type m_InverseOverlapWeight = 0;
        bool m_Kinematic = false;
        collision_layers_type m_On = DEFAULT_COLLISION_LAYER;
        collision_layers_type m_CollidesWith = ALL_COLLISION_LAYERS;
        vector3_type m_ResolvedVelocity;

        std::shared_ptr<impl_mover_index> m_Watcher;
        std::uint32_t m_WatchedRow = 0;
        bool m_BoundsNoted = false;
    };
}

#endif
