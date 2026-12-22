#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include "config.h"
#include "geometry.h"
#include "image.h"
#include "types.h"

namespace aether {

inline auto normalize_channel( const image& channel ) -> image
{
	float c_min = channel.data[ 0 ], c_max = channel.data[ 0 ];
	for ( float v : channel.data ) {
		c_min = std::min( c_min, v );
		c_max = std::max( c_max, v );
	}
	image out( channel.width, channel.height, 1 );
	if ( c_max - c_min > 1e-7f ) {
		for ( size_t i = 0; i < channel.data.size( ); ++i )
			out.data[ i ] = ( channel.data[ i ] - c_min ) / ( c_max - c_min );
	}
	return out;
}

inline auto extract_channel( const image& rgb, int c ) -> image
{
	image out( rgb.width, rgb.height, 1 );
	for ( int y = 0; y < rgb.height; ++y ) {
		for ( int x = 0; x < rgb.width; ++x )
			out.at( y, x ) = rgb.at( y, x, c );
	}
	return out;
}

inline auto combine_channels( const image& a, const image& b, float ka, float kb ) -> image
{
	image out( a.width, a.height, 1 );
	for ( size_t i = 0; i < out.data.size( ); ++i )
		out.data[ i ] = ka * a.data[ i ] + kb * b.data[ i ];
	return out;
}

struct spectral_decomposer {
	double filter_sigma = 1.0;

	auto decompose( const image& rgb, const std::string& mode = "natural_rgb" ) const -> spectral_channels
	{
		auto r = extract_channel( rgb, 0 );
		auto g = extract_channel( rgb, 1 );
		auto b = extract_channel( rgb, 2 );
		auto n = r.pixel_count( );
		std::string m = mode;
		for ( auto& c : m )
			c = ( char )std::tolower( ( unsigned char )c );

		image oiii_raw( r.width, r.height, 1 ), ha_raw( r.width, r.height, 1 ), sii_raw( r.width, r.height, 1 );

		if ( m == "hubble_sho" ) {
			sii_raw = r;
			ha_raw = g;
			oiii_raw = b;
		}
		else if ( m == "hoo_bicolor" ) {
			for ( size_t i = 0; i < n; ++i ) {
				ha_raw.data[ i ] = r.data[ i ];
				auto oiii = 0.5f * ( g.data[ i ] + b.data[ i ] );
				oiii_raw.data[ i ] = oiii;
				auto diff = std::max( 0.0f, r.data[ i ] - oiii );
				sii_raw.data[ i ] = std::max( 0.0f, diff );
			}
			auto smooth_diff = gaussian_filter( sii_raw, std::max( 2.0, filter_sigma * 3.0 ) );
			for ( size_t i = 0; i < n; ++i )
				sii_raw.data[ i ] = std::max( 0.0f, sii_raw.data[ i ] - 0.7f * smooth_diff.data[ i ] );
		}
		else {
			for ( size_t i = 0; i < n; ++i ) {
				auto oiii = std::max( 0.0f, 1.1f * b.data[ i ] + 0.9f * g.data[ i ] - 0.55f * r.data[ i ] );
				auto ha = std::max( 0.0f, 1.15f * r.data[ i ] - 0.3f * b.data[ i ] - 0.2f * g.data[ i ] );
				auto outer_shock = std::max( 0.0f, r.data[ i ] - 0.85f * ha );
				oiii_raw.data[ i ] = oiii;
				ha_raw.data[ i ] = ha;
				sii_raw.data[ i ] = outer_shock;
			}
			auto smooth_r = gaussian_filter( r, std::max( 2.0, filter_sigma * 2.0 ) );
			for ( size_t i = 0; i < n; ++i ) {
				auto detail = std::max( 0.0f, r.data[ i ] - smooth_r.data[ i ] );
				sii_raw.data[ i ] = std::max( 0.0f, sii_raw.data[ i ] + 0.3f * detail );
			}
		}

		spectral_channels out;
		out.oiii = normalize_channel( oiii_raw );
		out.ha = normalize_channel( ha_raw );
		out.sii = normalize_channel( sii_raw );
		return out;
	}

	auto to_sho_rgb( const spectral_channels& channels ) const -> image
	{
		image out( channels.ha.width, channels.ha.height, 3 );
		for ( int y = 0; y < out.height; ++y ) {
			for ( int x = 0; x < out.width; ++x ) {
				out.at( y, x, 0 ) = std::clamp( channels.sii.at( y, x ), 0.0f, 1.0f );
				out.at( y, x, 1 ) = std::clamp( channels.ha.at( y, x ), 0.0f, 1.0f );
				out.at( y, x, 2 ) = std::clamp( channels.oiii.at( y, x ), 0.0f, 1.0f );
			}
		}
		return out;
	}
};

struct ion_species_config {
	double radius_factor = 1.0;
	std::array< float, 3 > color{ 1, 1, 1 };
	double depth_multiplier = 1.0;
};

struct ionization_profile {
	ion_species_config oiii{ 0.65, { 0.08f, 0.88f, 0.95f }, 0.75 };
	ion_species_config ha{ 1.00, { 0.95f, 0.22f, 0.32f }, 1.00 };
	ion_species_config sii{ 1.25, { 0.96f, 0.68f, 0.12f }, 1.25 };
};

struct ionization_model {
	ionization_profile profile;

	auto compute_ionization_depths( const image& base_depth, const spectral_channels& channels ) const -> std::map< std::string, image >
	{
		int h = base_depth.height;
		int w = base_depth.width;

		auto thresh = ( float )percentile( channels.oiii.data, 80.0 );
		double sum_w = 0.0, sum_y = 0.0, sum_x = 0.0;
		for ( int y = 0; y < h; ++y ) {
			for ( int x = 0; x < w; ++x ) {
				float v = channels.oiii.at( y, x );
				if ( v > thresh ) {
					sum_w += v;
					sum_y += ( double )y * v;
					sum_x += ( double )x * v;
				}
			}
		}
		double cy = h / 2.0, cx = w / 2.0;
		if ( sum_w > 0.0 ) {
			cy = sum_y / sum_w;
			cx = sum_x / sum_w;
		}

		auto make_depth = [ & ]( const ion_species_config& cfg, float base_w, float shell_w ) -> image {
			std::vector< float > shell( ( size_t )w * h, 0.0f );
			float max_shell = 0.0f;
			for ( int y = 0; y < h; ++y ) {
				double yy = ( y - cy ) / ( h / 2.0 );
				for ( int x = 0; x < w; ++x ) {
					double xx = ( x - cx ) / ( w / 2.0 );
					double radius = std::sqrt( xx * xx + yy * yy );
					double rf = cfg.radius_factor;
					float v = ( float )std::sqrt( std::max( 0.0, rf * rf - radius * radius ) );
					shell[ ( size_t )y * w + x ] = v;
					max_shell = std::max( max_shell, v );
				}
			}
			if ( max_shell <= 0.0f )
				max_shell = 1.0f;
			image depth( w, h, 1 );
			for ( size_t i = 0; i < depth.data.size( ); ++i )
				depth.data[ i ] = ( base_w * base_depth.data[ i ] + shell_w * shell[ i ] / max_shell ) * ( float )cfg.depth_multiplier;
			return normalize_depth( depth );
		};

		std::map< std::string, image > out;
		out[ "oiii" ] = make_depth( profile.oiii, 0.5f, 0.5f );
		out[ "ha" ] = make_depth( profile.ha, 0.6f, 0.4f );
		out[ "sii" ] = make_depth( profile.sii, 0.4f, 0.6f );
		return out;
	}
};

struct spectral_reconstructor {
	ionization_model model;
	double depth_scale = 50.0;
	double threshold = 0.08;
	int subsample_step = 1;

	auto reconstruct_point_cloud( const spectral_channels& channels,
								  const std::map< std::string, image >& depths,
								  point_cloud& out ) const -> void
	{
		struct species {
			const char* name;
			const image* flux;
			const image* depth;
			std::array< float, 3 > color;
			int id;
		};
		species list[ 3 ] = {
			{ "oiii", &channels.oiii, &depths.at( "oiii" ), model.profile.oiii.color, 0 },
			{ "ha", &channels.ha, &depths.at( "ha" ), model.profile.ha.color, 1 },
			{ "sii", &channels.sii, &depths.at( "sii" ), model.profile.sii.color, 2 },
		};

		out.points.clear( );
		out.colors.clear( );
		out.species_ids.clear( );

		auto h = channels.ha.height;
		auto w = channels.ha.width;
		auto step = std::max( 1, subsample_step );
		for ( auto& sp : list ) {
			for ( int row = 0; row < h; row += step ) {
				for ( int col = 0; col < w; col += step ) {
					float flux = sp.flux->at( row, col );
					if ( !( flux > threshold ) )
						continue;
					float x = ( float )col - ( float )w / 2.0f;
					float y = -( ( float )row - ( float )h / 2.0f );
					float z = ( sp.depth->at( row, col ) - 0.5f ) * ( float )depth_scale;
					out.points.push_back( { x, y, z } );
					for ( int c = 0; c < 3; ++c )
						out.colors.push_back( std::clamp( flux * sp.color[ c ] * 1.3f, 0.0f, 1.0f ) );
					out.species_ids.push_back( sp.id );
				}
			}
		}
	}

	auto reconstruct_concentric_shells( const spectral_channels& channels,
										const std::map< std::string, image >& depths,
										double resolution_scale = 0.5 ) const -> std::map< std::string, mesh >
	{
		struct species {
			const char* name;
			const image* flux;
			const image* depth;
			std::array< float, 3 > color;
		};
		species list[ 3 ] = {
			{ "oiii", &channels.oiii, &depths.at( "oiii" ), model.profile.oiii.color },
			{ "ha", &channels.ha, &depths.at( "ha" ), model.profile.ha.color },
			{ "sii", &channels.sii, &depths.at( "sii" ), model.profile.sii.color },
		};

		int h = channels.ha.height;
		int w = channels.ha.width;
		int target_w = std::max( 16, ( int )( w * resolution_scale ) );
		int target_h = std::max( 16, ( int )( h * resolution_scale ) );
		auto x_coords = linspace( -target_w / 2.0, target_w / 2.0, target_w );
		auto y_coords = linspace( target_h / 2.0, -target_h / 2.0, target_h );
		int num_cells_x = target_w - 1;
		int num_cells_y = target_h - 1;
		auto num_grid = ( size_t )target_w * target_h;
		auto offset = ( int )num_grid;

		std::map< std::string, mesh > shells;
		for ( auto& sp : list ) {
			auto res_flux = resize_image( *sp.flux, target_w, target_h );
			auto res_depth = resize_image( *sp.depth, target_w, target_h );

			float thresh = ( float )threshold;
			mesh shell;
			shell.points.resize( num_grid * 2 );
			shell.rgb.resize( num_grid * 2 * 3 );
			for ( int y = 0; y < target_h; ++y ) {
				for ( int x = 0; x < target_w; ++x ) {
					size_t idx = ( size_t )y * target_w + x;
					auto taper = std::clamp( ( res_flux.at( y, x ) - thresh * 0.5f ) / ( thresh * 1.5f + 1e-6f ), 0.0f, 1.0f );
					taper = 0.5f * ( 1.0f - ( float )std::cos( 3.14159265358979323846 * taper ) );
					auto shaped_depth = std::max( 0.0f, res_depth.at( y, x ) * taper );
					float z_front = shaped_depth * ( float )( depth_scale * 0.5 );
					shell.points[ idx ] = { x_coords[ x ], y_coords[ y ], z_front };
					shell.points[ num_grid + idx ] = { x_coords[ x ], y_coords[ y ], -z_front };
					auto flux = res_flux.at( y, x );
					for ( int c = 0; c < 3; ++c ) {
						auto v = ( uint8_t )std::lround( std::clamp( flux * sp.color[ c ] * 255.0f, 0.0f, 255.0f ) );
						shell.rgb[ idx * 3 + c ] = v;
						shell.rgb[ ( num_grid + idx ) * 3 + c ] = v;
					}
				}
			}

			std::vector< uint8_t > quad_mask( ( size_t )num_cells_y * num_cells_x, 0 );
			bool any = false;
			for ( int r = 0; r < num_cells_y; ++r ) {
				for ( int c = 0; c < num_cells_x; ++c ) {
					bool m = res_flux.at( r, c ) > thresh || res_flux.at( r + 1, c ) > thresh ||
							 res_flux.at( r, c + 1 ) > thresh || res_flux.at( r + 1, c + 1 ) > thresh;
					quad_mask[ ( size_t )r * num_cells_x + c ] = m ? 1 : 0;
					any = any || m;
				}
			}
			if ( !any )
				std::fill( quad_mask.begin( ), quad_mask.end( ), 1 );

			for ( int r = 0; r < num_cells_y; ++r ) {
				for ( int c = 0; c < num_cells_x; ++c ) {
					if ( !quad_mask[ ( size_t )r * num_cells_x + c ] )
						continue;
					int a = r * target_w + c, b = a + 1, d = ( r + 1 ) * target_w + c, e = d + 1;
					shell.triangles.insert( shell.triangles.end( ), { a, d, b, b, d, e } );
					shell.triangles.insert( shell.triangles.end( ), { a + offset, b + offset, d + offset, b + offset, e + offset, d + offset } );

					bool top = ( r == 0 ) || !quad_mask[ ( size_t )( r - 1 ) * num_cells_x + c ];
					bool bot = ( r == num_cells_y - 1 ) || !quad_mask[ ( size_t )( r + 1 ) * num_cells_x + c ];
					bool left = ( c == 0 ) || !quad_mask[ ( size_t )r * num_cells_x + ( c - 1 ) ];
					bool right = ( c == num_cells_x - 1 ) || !quad_mask[ ( size_t )r * num_cells_x + ( c + 1 ) ];
					auto add_wall = [ & ]( int e0, int e1 ) {
						shell.triangles.insert( shell.triangles.end( ), { e0, e1, e1 + offset, e0, e1 + offset, e0 + offset } );
					};
					if ( top )
						add_wall( a, b );
					if ( right )
						add_wall( b, e );
					if ( bot )
						add_wall( e, d );
					if ( left )
						add_wall( d, a );
				}
			}

			taubin_smooth( shell, 10 );
			compute_normals( shell );
			shells[ sp.name ] = std::move( shell );
		}
		return shells;
	}

	auto reconstruct_spectral_volume( const spectral_channels& channels,
									  const std::map< std::string, image >& depths,
									  int depth_layers = 48,
									  double resolution_scale = 0.5 ) const -> volume
	{
		int h = channels.ha.height;
		int w = channels.ha.width;
		int target_w = std::max( 16, ( int )( w * resolution_scale ) );
		int target_h = std::max( 16, ( int )( h * resolution_scale ) );
		int d = std::max( 8, depth_layers );

		auto res_oiii = resize_image( channels.oiii, target_w, target_h );
		auto res_ha = resize_image( channels.ha, target_w, target_h );
		auto res_sii = resize_image( channels.sii, target_w, target_h );
		auto dep_oiii = resize_image( depths.at( "oiii" ), target_w, target_h );
		auto dep_ha = resize_image( depths.at( "ha" ), target_w, target_h );
		auto dep_sii = resize_image( depths.at( "sii" ), target_w, target_h );

		volume vol( target_w, target_h, d );
		vol.origin = { -target_w / 2.0f, -target_h / 2.0f, -d / 2.0f };
		vol.spacing = { 1, 1, 1 };
		vol.rgb.assign( vol.density.size( ) * 3, 0 );

		auto sigma_sq = ( float )( ( 1.6 / ( double )d ) * ( 1.6 / ( double )d ) );
		auto col_oiii = model.profile.oiii.color;
		auto col_ha = model.profile.ha.color;
		auto col_sii = model.profile.sii.color;

		for ( int z = 0; z < d; ++z ) {
			float zi = ( float )z / ( float )( d - 1 );
			for ( int y = 0; y < target_h; ++y ) {
				for ( int x = 0; x < target_w; ++x ) {
					auto g_oiii = res_oiii.at( y, x ) * std::exp( -( zi - dep_oiii.at( y, x ) ) * ( zi - dep_oiii.at( y, x ) ) / ( 2.0f * sigma_sq ) );
					auto g_ha = res_ha.at( y, x ) * std::exp( -( zi - dep_ha.at( y, x ) ) * ( zi - dep_ha.at( y, x ) ) / ( 2.0f * sigma_sq ) );
					auto g_sii = res_sii.at( y, x ) * std::exp( -( zi - dep_sii.at( y, x ) ) * ( zi - dep_sii.at( y, x ) ) / ( 2.0f * sigma_sq ) );
					vol.at( x, y, z ) = g_oiii + g_ha + g_sii;
					size_t idx = ( ( size_t )z * target_h + y ) * target_w + x;
					for ( int c = 0; c < 3; ++c ) {
						auto v = g_oiii * col_oiii[ c ] + g_ha * col_ha[ c ] + g_sii * col_sii[ c ];
						vol.rgb[ idx * 3 + c ] = ( uint8_t )std::lround( std::clamp( v * 255.0f, 0.0f, 255.0f ) );
					}
				}
			}
		}
		return vol;
	}
};

}  // namespace aether
