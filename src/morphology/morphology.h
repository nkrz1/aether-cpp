#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "config.h"
#include "geometry.h"
#include "image.h"
#include "types.h"

namespace aether {

struct morphology_model {
	std::string model_type = "bipolar";
	double inclination_deg = 45.0;
	double position_angle_deg = 0.0;

	// bipolar
	double waist_radius = 0.35;
	double expansion_factor = 1.3;
	double lobe_power = 1.4;

	// toroidal
	double major_radius = 0.65;
	double minor_radius = 0.28;
	double axial_scale = 0.75;

	// ellipsoidal
	std::array< double, 3 > semi_axes{ 0.9, 0.7, 1.1 };
	double shell_thickness = 0.25;

	auto get_rotation_matrix( ) const -> std::array< std::array< float, 3 >, 3 >
	{
		auto inc = ( float )( inclination_deg * 3.14159265358979323846 / 180.0 );
		auto pa = ( float )( position_angle_deg * 3.14159265358979323846 / 180.0 );
		std::array< std::array< float, 3 >, 3 > r_z{ {
			{ std::cos( pa ), -std::sin( pa ), 0.0f },
			{ std::sin( pa ), std::cos( pa ), 0.0f },
			{ 0.0f, 0.0f, 1.0f },
		} };
		std::array< std::array< float, 3 >, 3 > r_x{ {
			{ 1.0f, 0.0f, 0.0f },
			{ 0.0f, std::cos( inc ), -std::sin( inc ) },
			{ 0.0f, std::sin( inc ), std::cos( inc ) },
		} };
		std::array< std::array< float, 3 >, 3 > out{ };
		for ( int i = 0; i < 3; ++i ) {
			for ( int j = 0; j < 3; ++j ) {
				float s = 0.0f;
				for ( int k = 0; k < 3; ++k )
					s += r_z[ i ][ k ] * r_x[ k ][ j ];
				out[ i ][ j ] = s;
			}
		}
		return out;
	}

	auto compute_density( float x, float y, float z ) const -> float
	{
		auto rot = get_rotation_matrix( );
		float xp = x * rot[ 0 ][ 0 ] + y * rot[ 1 ][ 0 ] + z * rot[ 2 ][ 0 ];
		float yp = x * rot[ 0 ][ 1 ] + y * rot[ 1 ][ 1 ] + z * rot[ 2 ][ 1 ];
		float zp = x * rot[ 0 ][ 2 ] + y * rot[ 1 ][ 2 ] + z * rot[ 2 ][ 2 ];

		if ( model_type == "toroidal" ) {
			auto r_plane = std::sqrt( xp * xp + yp * yp );
			auto dist_ring = std::sqrt( ( r_plane - ( float )major_radius ) * ( r_plane - ( float )major_radius ) +
										( zp / ( float )axial_scale ) * ( zp / ( float )axial_scale ) );
			auto density = std::exp( -( dist_ring * dist_ring ) / ( 2.0f * ( float )( minor_radius * minor_radius ) ) );
			auto central_cavity = 1.0f - std::exp( -( r_plane * r_plane ) / 0.05f );
			return density * central_cavity;
		}
		if ( model_type == "ellipsoidal" ) {
			auto a = ( float )semi_axes[ 0 ], b = ( float )semi_axes[ 1 ], c = ( float )semi_axes[ 2 ];
			auto ellip_dist = std::sqrt( ( xp / a ) * ( xp / a ) + ( yp / b ) * ( yp / b ) + ( zp / c ) * ( zp / c ) );
			auto shell = std::exp( -( ( ellip_dist - 0.85f ) * ( ellip_dist - 0.85f ) ) /
								   ( 2.0f * ( float )( shell_thickness * shell_thickness ) ) );
			return shell;
		}

		// bipolar
		auto abs_z = std::abs( zp );
		auto r_env = ( float )waist_radius * ( 1.0f + ( float )expansion_factor * std::pow( abs_z, ( float )lobe_power ) );
		auto r_perp = std::sqrt( xp * xp + yp * yp );
		float shell_sigma = 0.22f;
		auto shell_dist = ( r_perp - r_env ) * ( r_perp - r_env );
		auto density_shell = std::exp( -shell_dist / ( 2.0f * ( shell_sigma * shell_sigma ) ) );
		auto z_falloff = std::exp( -( zp * zp ) / 2.5f );
		auto core_boost = std::exp( -( r_perp * r_perp + zp * zp ) / ( 2.0f * ( float )( waist_radius * waist_radius ) ) ) * 0.8f;
		return density_shell * z_falloff + core_boost;
	}
};

inline auto create_morphology_model( const std::string& model_type, double inclination_deg = 45.0,
									 double position_angle_deg = 0.0 ) -> morphology_model
{
	std::string m = model_type;
	for ( auto& c : m )
		c = ( char )std::tolower( ( unsigned char )c );
	if ( m != "bipolar" && m != "toroidal" && m != "ellipsoidal" )
		throw std::runtime_error( "Unknown morphology model type: " + model_type );
	morphology_model out;
	out.model_type = m;
	out.inclination_deg = inclination_deg;
	out.position_angle_deg = position_angle_deg;
	return out;
}

inline auto extract_isosurface( const volume& vol, float iso ) -> mesh
{
	mesh out;
	const int nx = vol.nx, ny = vol.ny, nz = vol.nz;
	if ( nx < 2 || ny < 2 || nz < 2 )
		return out;

	auto world_pos = [ & ]( int x, int y, int z ) -> vec3 {
		return { vol.origin.x + x * vol.spacing.x, vol.origin.y + y * vol.spacing.y, vol.origin.z + z * vol.spacing.z };
	};

	const int tet_offsets[ 6 ][ 4 ][ 3 ] = {
		{ { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 1, 1, 1 } },
		{ { 0, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 }, { 1, 1, 1 } },
		{ { 0, 0, 0 }, { 0, 1, 0 }, { 0, 1, 1 }, { 1, 1, 1 } },
		{ { 0, 0, 0 }, { 0, 1, 1 }, { 0, 0, 1 }, { 1, 1, 1 } },
		{ { 0, 0, 0 }, { 0, 0, 1 }, { 1, 0, 1 }, { 1, 1, 1 } },
		{ { 0, 0, 0 }, { 1, 0, 1 }, { 1, 0, 0 }, { 1, 1, 1 } },
	};
	const int tet_edges[ 6 ][ 2 ] = { { 0, 1 }, { 0, 2 }, { 0, 3 }, { 1, 2 }, { 1, 3 }, { 2, 3 } };

	for ( int z = 0; z < nz - 1; ++z ) {
		for ( int y = 0; y < ny - 1; ++y ) {
			for ( int x = 0; x < nx - 1; ++x ) {
				for ( int t = 0; t < 6; ++t ) {
					vec3 pos[ 4 ];
					float val[ 4 ];
					for ( int v = 0; v < 4; ++v ) {
						int cx = x + tet_offsets[ t ][ v ][ 0 ];
						int cy = y + tet_offsets[ t ][ v ][ 1 ];
						int cz = z + tet_offsets[ t ][ v ][ 2 ];
						pos[ v ] = world_pos( cx, cy, cz );
						val[ v ] = vol.at( cx, cy, cz );
					}
					std::vector< vec3 > pts;
					for ( int e = 0; e < 6; ++e ) {
						int a = tet_edges[ e ][ 0 ], b = tet_edges[ e ][ 1 ];
						bool ina = val[ a ] > iso, inb = val[ b ] > iso;
						if ( ina == inb )
							continue;
						float denom = val[ a ] - val[ b ];
						float u = std::fabs( denom ) > 1e-12f ? ( val[ a ] - iso ) / denom : 0.5f;
						u = std::clamp( u, 0.0f, 1.0f );
						pts.push_back( pos[ a ] + ( pos[ b ] - pos[ a ] ) * u );
					}
					if ( pts.size( ) == 3 ) {
						auto base = ( int )out.points.size( );
						out.points.insert( out.points.end( ), pts.begin( ), pts.end( ) );
						out.triangles.insert( out.triangles.end( ), { base, base + 1, base + 2 } );
					}
					else if ( pts.size( ) == 4 ) {
						auto base = ( int )out.points.size( );
						out.points.insert( out.points.end( ), pts.begin( ), pts.end( ) );
						out.triangles.insert( out.triangles.end( ), { base, base + 1, base + 2, base, base + 2, base + 3 } );
					}
				}
			}
		}
	}
	return out;
}

struct morphological_deprojector {
	morphology_model model;

	auto deproject_volume( const image& rgb, int grid_size = 64, double spatial_extent = 1.2 ) const -> volume
	{
		int h = rgb.height;
		int w = rgb.width;
		auto gray = to_grayscale( rgb );
		auto coords = linspace( -spatial_extent, spatial_extent, grid_size );
		int n = ( int )coords.size( );

		volume vol( n, n, n );
		vol.origin = { ( float )( -spatial_extent * 100.0 ), ( float )( -spatial_extent * 100.0 ), ( float )( -spatial_extent * 100.0 ) };
		auto spacing_val = ( float )( ( 2.0 * spatial_extent ) / ( n - 1 ) * 100.0 );
		vol.spacing = { spacing_val, spacing_val, spacing_val };
		vol.rgb.assign( vol.density.size( ) * 3, 0 );

		for ( int k = 0; k < n; ++k ) {
			float z = coords[ k ];
			for ( int j = 0; j < n; ++j ) {
				float y = coords[ j ];
				for ( int i = 0; i < n; ++i ) {
					float x = coords[ i ];
					auto morph = model.compute_density( x, y, z );
					double u = ( ( double )x / ( 2.0 * spatial_extent ) + 0.5 ) * ( w - 1 );
					double v = ( -( double )y / ( 2.0 * spatial_extent ) + 0.5 ) * ( h - 1 );
					float intensity = sample_bilinear( gray, u, v );
					auto r_norm = ( float )( std::sqrt( x * x + y * y + z * z ) / spatial_extent );
					auto taper = std::clamp( ( 1.0f - r_norm ) / 0.15f, 0.0f, 1.0f );
					taper = 0.5f * ( 1.0f - ( float )std::cos( 3.14159265358979323846 * taper ) );
					vol.at( i, j, k ) = morph * std::pow( intensity, 0.8f ) * taper;
					size_t idx = ( ( size_t )k * n + j ) * n + i;
					for ( int c = 0; c < 3; ++c ) {
						auto s = sample_bilinear( rgb, u, v, c );
						auto v3 = std::clamp( s * ( morph * 1.2f ), 0.0f, 1.0f ) * 255.0f;
						vol.rgb[ idx * 3 + c ] = ( uint8_t )std::lround( v3 );
					}
				}
			}
		}
		return vol;
	}

	auto deproject_point_cloud( const image& rgb, point_cloud& out, int num_points = 40000,
								double spatial_extent = 1.2, double scale = 100.0, unsigned seed = 42 ) const -> void
	{
		std::mt19937 rng( seed );
		std::uniform_real_distribution< float > uni( -1.0f, 1.0f );
		std::uniform_real_distribution< double > pick( 0.0, 1.0 );
		int h = rgb.height;
		int w = rgb.width;
		auto gray = to_grayscale( rgb );

		auto num_candidates = ( size_t )std::max( 1, num_points ) * 6;
		std::vector< float > cand_x( num_candidates ), cand_y( num_candidates ), cand_z( num_candidates );
		std::vector< vec3 > cand_pos( num_candidates );
		std::vector< double > weights( num_candidates );
		std::vector< double > cdf( num_candidates );
		std::vector< float > cand_u( num_candidates ), cand_v( num_candidates );

		double sum = 0.0;
		for ( size_t i = 0; i < num_candidates; ++i ) {
			cand_x[ i ] = uni( rng ) * ( float )spatial_extent;
			cand_y[ i ] = uni( rng ) * ( float )spatial_extent;
			cand_z[ i ] = uni( rng ) * ( float )spatial_extent;
			auto density = model.compute_density( cand_x[ i ], cand_y[ i ], cand_z[ i ] );
			double u = ( ( double )cand_x[ i ] / ( 2.0 * spatial_extent ) + 0.5 ) * ( w - 1 );
			double v = ( -( double )cand_y[ i ] / ( 2.0 * spatial_extent ) + 0.5 ) * ( h - 1 );
			cand_u[ i ] = ( float )std::clamp( u, 0.0, ( double )w - 1 );
			cand_v[ i ] = ( float )std::clamp( v, 0.0, ( double )h - 1 );
			auto intensity = sample_bilinear( gray, cand_u[ i ], cand_v[ i ] );
			auto weight = ( double )density * std::pow( ( double )intensity, 0.75 );
			weights[ i ] = weight;
			sum += weight;
			cdf[ i ] = sum;
		}

		out.points.clear( );
		out.colors.clear( );
		out.species_ids.clear( );
		if ( sum <= 1e-7 )
			return;

		std::vector< uint8_t > chosen( num_candidates, 0 );
		auto target = ( size_t )std::min( num_points, ( int )num_candidates );
		for ( size_t count = 0; count < target; ) {
			auto r = pick( rng ) * sum;
			auto it = std::lower_bound( cdf.begin( ), cdf.end( ), r );
			size_t idx = ( size_t )std::distance( cdf.begin( ), it );
			if ( idx >= num_candidates )
				idx = num_candidates - 1;
			while ( chosen[ idx ] ) {
				idx = ( idx + 1 ) % num_candidates;
				if ( ( int )count >= num_candidates )
					break;
			}
			if ( chosen[ idx ] )
				continue;
			chosen[ idx ] = 1;
			count++;
			out.points.push_back( { cand_x[ idx ] * ( float )scale, cand_y[ idx ] * ( float )scale, cand_z[ idx ] * ( float )scale } );
			for ( int c = 0; c < 3; ++c )
				out.colors.push_back( std::clamp( sample_bilinear( rgb, cand_u[ idx ], cand_v[ idx ], c ), 0.0f, 1.0f ) );
		}
	}

	auto deproject_surface_mesh( const image& rgb, int grid_size = 48, float iso_value = 0.25f,
								 double spatial_extent = 1.2 ) const -> mesh
	{
		auto vol = deproject_volume( rgb, grid_size, spatial_extent );
		auto result = extract_isosurface( vol, iso_value );
		if ( result.points.empty( ) )
			result = extract_isosurface( vol, 0.08f );
		if ( result.points.empty( ) )
			return result;

		taubin_smooth( result, 10 );

		int h = rgb.height;
		int w = rgb.width;
		auto extent_val = spatial_extent * 100.0;
		result.rgb.resize( result.points.size( ) * 3 );
		for ( size_t i = 0; i < result.points.size( ); ++i ) {
			auto& p = result.points[ i ];
			auto u_norm = std::clamp( ( double )p.x / ( 2.0 * extent_val ) + 0.5, 0.0, 1.0 );
			auto v_norm = std::clamp( -( double )p.y / ( 2.0 * extent_val ) + 0.5, 0.0, 1.0 );
			auto u = u_norm * ( w - 1 );
			auto v = v_norm * ( h - 1 );
			for ( int c = 0; c < 3; ++c ) {
				auto s = std::clamp( sample_bilinear( rgb, u, v, c ), 0.0f, 1.0f );
				result.rgb[ i * 3 + c ] = ( uint8_t )std::lround( s * 255.0f );
			}
		}
		compute_normals( result );
		return result;
	}
};

struct camera_pose {
	vec3 position;
	vec3 focal;
	vec3 up;
};

struct camera_path_generator {
	static auto generate_orbit( float radius = 260.0f, float elevation_deg = 25.0f, int num_frames = 48 ) -> std::vector< camera_pose >
	{
		auto elev = elevation_deg * 3.14159265358979323846f / 180.0f;
		std::vector< camera_pose > trajectory;
		trajectory.reserve( num_frames );
		for ( int i = 0; i < num_frames; ++i ) {
			float a = ( float )( 2.0 * 3.14159265358979323846 * ( double )i / ( double )num_frames );
			vec3 pos{ radius * std::cos( a ) * std::cos( elev ), radius * std::sin( a ) * std::cos( elev ), radius * std::sin( elev ) };
			trajectory.push_back( { pos, { 0, 0, 0 }, { 0, 0, 1 } } );
		}
		return trajectory;
	}

	static auto generate_fly_through( float start_dist = 320.0f, float end_dist = -280.0f, int num_frames = 48 ) -> std::vector< camera_pose >
	{
		std::vector< camera_pose > trajectory;
		trajectory.reserve( num_frames );
		for ( int i = 0; i < num_frames; ++i ) {
			float t = num_frames > 1 ? ( float )i / ( float )( num_frames - 1 ) : 0.0f;
			float z = start_dist + ( end_dist - start_dist ) * t;
			float x = 35.0f * std::sin( 2.0f * 3.14159265358979323846f * t );
			float y = 20.0f * std::cos( 2.0f * 3.14159265358979323846f * t );
			trajectory.push_back( { { x, y, z }, { 0, 0, z - 80.0f }, { 0, 1, 0 } } );
		}
		return trajectory;
	}
};

}  // namespace aether
