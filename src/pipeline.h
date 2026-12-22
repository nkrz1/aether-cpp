#pragma once
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "config.h"
#include "dataset.h"
#include "depth.h"
#include "exporters.h"
#include "geometry.h"
#include "image.h"
#include "morphology.h"
#include "rendering.h"
#include "spectral.h"
#include "types.h"

namespace aether {

struct pipeline_result {
	image rgb;
	image depth;
	std::string representation = "point_cloud";
	bool spectral = false;
	bool deprojected = false;
	point_cloud cloud;
	mesh geometry_mesh;
	volume vol;
	std::map< std::string, mesh > shells;
	spectral_channels channels;
	std::map< std::string, image > ion_depths;
};

struct nebula_pipeline {
	aether_config cfg;
	std::unique_ptr< depth_estimator > estimator;
	point_cloud_reconstructor pc_rec;
	mesh_reconstructor mesh_rec;
	volume_reconstructor vol_rec;
	spectral_decomposer decomposer;
	ionization_model ion_model;
	spectral_reconstructor spec_rec;
	morphological_deprojector deproj;

	explicit nebula_pipeline( const aether_config& config ) : cfg( config )
	{
		estimator = create_depth_estimator( cfg.depth.model_type, cfg.device,
											cfg.depth.astronomical_radial_weight, 0.5,
											cfg.depth.astronomical_power );

		pc_rec.depth_scale = cfg.geometry.point_cloud.depth_scale;
		pc_rec.subsample_step = cfg.geometry.point_cloud.subsample_step;
		pc_rec.threshold = cfg.geometry.point_cloud.threshold;
		pc_rec.remove_star_outliers = cfg.geometry.point_cloud.remove_star_outliers;

		mesh_rec.depth_scale = cfg.geometry.mesh.depth_scale;
		mesh_rec.resolution_scale = cfg.geometry.mesh.resolution_scale;
		mesh_rec.smooth_iterations = cfg.geometry.mesh.smooth_iterations;
		mesh_rec.double_sided = cfg.geometry.mesh.double_sided;
		mesh_rec.threshold = cfg.geometry.mesh.threshold;
		mesh_rec.remove_star_outliers = cfg.geometry.mesh.remove_star_outliers;
		mesh_rec.close_mesh = cfg.geometry.mesh.close_mesh;
		mesh_rec.taper_edges = cfg.geometry.mesh.taper_edges;

		vol_rec.depth_layers = cfg.geometry.volume.depth_layers;
		vol_rec.thickness_factor = cfg.geometry.volume.thickness_factor;
		vol_rec.gaussian_sigma = cfg.geometry.volume.gaussian_sigma;

		decomposer.filter_sigma = cfg.spectral.filter_sigma;
		ion_model.profile.oiii = { cfg.spectral.oiii_radius, { 0.08f, 0.88f, 0.95f }, 0.75 };
		ion_model.profile.ha = { cfg.spectral.ha_radius, { 0.95f, 0.22f, 0.32f }, 1.00 };
		ion_model.profile.sii = { cfg.spectral.sii_radius, { 0.96f, 0.68f, 0.12f }, 1.25 };

		spec_rec.model = ion_model;
		spec_rec.depth_scale = cfg.geometry.point_cloud.depth_scale;
		spec_rec.threshold = cfg.geometry.point_cloud.threshold;
		spec_rec.subsample_step = cfg.geometry.point_cloud.subsample_step;

		deproj.model = create_morphology_model( cfg.morphology.model_type,
											   cfg.morphology.inclination_deg,
											   cfg.morphology.position_angle_deg );
	}

	auto process( const image& rgb, std::optional< std::string > representation = std::nullopt,
				  std::optional< bool > spectral = std::nullopt,
				  std::optional< bool > deproject = std::nullopt ) -> pipeline_result
	{
		pipeline_result res;
		res.rgb = rgb;
		res.depth = estimator->estimate( rgb );
		if ( cfg.depth.invert ) {
			for ( float& v : res.depth.data )
				v = 1.0f - v;
		}

		auto rep_mode = representation.value_or( cfg.geometry.representation );
		auto use_spectral = spectral.value_or( cfg.spectral.enabled );
		auto use_deproject = deproject.value_or( cfg.morphology.enabled );
		res.representation = rep_mode;
		res.spectral = use_spectral;
		res.deprojected = use_deproject;

		if ( use_deproject ) {
			if ( rep_mode == "point_cloud" )
				deproj.deproject_point_cloud( rgb, res.cloud, cfg.morphology.num_points );
			else if ( rep_mode == "mesh" )
				res.geometry_mesh = deproj.deproject_surface_mesh( rgb, cfg.morphology.grid_size );
			else if ( rep_mode == "volume" )
				res.vol = deproj.deproject_volume( rgb, cfg.morphology.grid_size );
			else
				throw std::runtime_error( "Unsupported representation: " + rep_mode );
			return res;
		}

		if ( use_spectral ) {
			res.channels = decomposer.decompose( rgb, cfg.spectral.mode );
			res.ion_depths = ion_model.compute_ionization_depths( res.depth, res.channels );
			if ( rep_mode == "point_cloud" )
				spec_rec.reconstruct_point_cloud( res.channels, res.ion_depths, res.cloud );
			else if ( rep_mode == "mesh" )
				res.shells = spec_rec.reconstruct_concentric_shells( res.channels, res.ion_depths,
																	cfg.geometry.mesh.resolution_scale );
			else if ( rep_mode == "volume" )
				res.vol = spec_rec.reconstruct_spectral_volume( res.channels, res.ion_depths,
															   cfg.geometry.volume.depth_layers );
			else
				throw std::runtime_error( "Unsupported representation: " + rep_mode );
		}
		else {
			if ( rep_mode == "point_cloud" )
				pc_rec.reconstruct( rgb, res.depth, res.cloud );
			else if ( rep_mode == "mesh" )
				mesh_rec.reconstruct( rgb, res.depth, res.geometry_mesh );
			else if ( rep_mode == "volume" )
				vol_rec.reconstruct( rgb, res.depth, res.vol );
			else
				throw std::runtime_error( "Unsupported representation: " + rep_mode );
		}
		return res;
	}

	auto build_scene( const pipeline_result& res ) const -> scene_view
	{
		scene_view view;
		view.background = cfg.rendering.background_color;
		view.colormap = cfg.rendering.colormap;
		view.point_size = ( float )cfg.rendering.point_size;
		view.add_stars = cfg.rendering.starfield.enabled;
		view.star_spread = ( float )cfg.rendering.starfield.spread * 1.333f;

		if ( res.spectral && !res.deprojected && res.representation == "mesh" ) {
			view.type = scene_view::kind::shells;
			view.shells = &res.shells;
		}
		else if ( res.representation == "point_cloud" ) {
			view.type = scene_view::kind::point_cloud;
			view.cloud = &res.cloud;
		}
		else if ( res.representation == "mesh" ) {
			view.type = scene_view::kind::mesh;
			view.mesh_data = &res.geometry_mesh;
		}
		else if ( res.representation == "volume" ) {
			view.type = scene_view::kind::volume;
			view.vol = &res.vol;
		}

		if ( view.type == scene_view::kind::mesh || view.type == scene_view::kind::shells ) {
			auto b = scene_bounds( view );
			auto dim = std::max( { b[ 1 ] - b[ 0 ], b[ 3 ] - b[ 2 ], 10.0f } );
			view.star_spread = dim * 2.2f;
		}
		return view;
	}

	auto render( const pipeline_result& res, const camera_pose* cam_override = nullptr ) const -> frame
	{
		auto view = build_scene( res );
		auto cam = cam_override ? *cam_override : default_camera( view );
		return render_scene( view, cam );
	}

	auto render_cinematic( const pipeline_result& res, const std::string& output_path,
						   const std::string& mode = "orbit", int num_frames = 48 ) const -> void
	{
		auto view = build_scene( res );
		auto trajectory = mode == "fly_through"
							  ? camera_path_generator::generate_fly_through( 320.0f, -280.0f, num_frames )
							  : camera_path_generator::generate_orbit( 260.0f, 25.0f, num_frames );
		std::vector< frame > frames;
		for ( auto& pose : trajectory )
			frames.push_back( render_scene( view, pose ) );

		auto lower = output_path;
		for ( auto& c : lower )
			c = ( char )std::tolower( ( unsigned char )c );
		if ( lower.size( ) >= 4 && lower.substr( lower.size( ) - 4 ) == ".gif" ) {
			write_gif( output_path, frames, 24 );
		}
		else if ( !frames.empty( ) ) {
			ensure_parent( output_path );
			save_png( output_path, frames[ 0 ].width, frames[ 0 ].height, frames[ 0 ].rgb.data( ), 3 );
		}
	}

	auto export_result( const pipeline_result& res, const std::string& output_path ) const -> void
	{
		std::filesystem::path path( output_path );
		if ( res.spectral && !res.deprojected && res.representation == "mesh" ) {
			auto stem = path.stem( ).string( );
			auto suffix = path.extension( ).string( );
			if ( suffix.empty( ) )
				suffix = ".ply";
			for ( auto& kv : res.shells ) {
				auto dest = ( path.parent_path( ) / ( stem + "_" + kv.first + suffix ) ).string( );
				export_mesh( dest, kv.second );
			}
			return;
		}
		if ( res.representation == "point_cloud" )
			export_point_cloud( output_path, res.cloud );
		else if ( res.representation == "mesh" )
			export_mesh( output_path, res.geometry_mesh );
		else if ( res.representation == "volume" )
			export_volume( output_path, res.vol );
	}
};

}  // namespace aether
