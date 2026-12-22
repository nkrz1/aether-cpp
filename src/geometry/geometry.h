#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <queue>
#include <stdexcept>
#include <vector>

#include "config.h"
#include "image.h"
#include "types.h"

namespace aether {

inline auto linspace( double a, double b, int n ) -> std::vector< float >
{
	std::vector< float > out( std::max( 1, n ) );
	if ( n <= 1 ) {
		if ( n == 1 )
			out[ 0 ] = ( float )a;
		return out;
	}
	for ( int i = 0; i < n; ++i )
		out[ i ] = ( float )( a + ( b - a ) * ( double )i / ( double )( n - 1 ) );
	return out;
}

inline auto taubin_smooth( mesh& m, int iterations, float lambda = 0.5f, float mu = -0.53f ) -> void
{
	if ( iterations <= 0 || m.points.empty( ) || m.triangles.empty( ) )
		return;

	auto n = m.points.size( );
	std::vector< std::vector< int > > neighbors( n );
	for ( size_t t = 0; t + 2 < m.triangles.size( ); t += 3 ) {
		int a = m.triangles[ t ], b = m.triangles[ t + 1 ], c = m.triangles[ t + 2 ];
		neighbors[ a ].push_back( b ); neighbors[ a ].push_back( c );
		neighbors[ b ].push_back( a ); neighbors[ b ].push_back( c );
		neighbors[ c ].push_back( a ); neighbors[ c ].push_back( b );
	}

	auto pass = [ & ]( float factor ) {
		std::vector< vec3 > next = m.points;
		for ( size_t i = 0; i < n; ++i ) {
			if ( neighbors[ i ].empty( ) )
				continue;
			vec3 sum{ 0, 0, 0 };
			for ( int j : neighbors[ i ] )
				sum = sum + m.points[ j ];
			auto avg = sum * ( 1.0f / ( float )neighbors[ i ].size( ) );
			next[ i ] = m.points[ i ] + ( avg - m.points[ i ] ) * factor;
		}
		m.points.swap( next );
	};

	for ( int it = 0; it < iterations; ++it ) {
		pass( lambda );
		pass( mu );
	}
}

inline auto compute_normals( mesh& m ) -> void
{
	m.normals.assign( m.points.size( ), vec3{ 0, 0, 0 } );
	for ( size_t t = 0; t + 2 < m.triangles.size( ); t += 3 ) {
		int a = m.triangles[ t ], b = m.triangles[ t + 1 ], c = m.triangles[ t + 2 ];
		auto nrm = normalize( cross( m.points[ b ] - m.points[ a ], m.points[ c ] - m.points[ a ] ) );
		m.normals[ a ] = m.normals[ a ] + nrm;
		m.normals[ b ] = m.normals[ b ] + nrm;
		m.normals[ c ] = m.normals[ c ] + nrm;
	}
	for ( auto& v : m.normals )
		v = normalize( v );
}

// Keep the largest connected component of a boolean grid; drop tiny islands.
inline auto filter_largest_component( std::vector< uint8_t >& mask, int rows, int cols, double keep_ratio = 0.03 ) -> void
{
	const int total = rows * cols;
	std::vector< int > labels( total, 0 );
	int num_features = 0;
	std::vector< int > sizes;
	std::vector< int > stack;
	for ( int start = 0; start < total; ++start ) {
		if ( !mask[ start ] || labels[ start ] != 0 )
			continue;
		num_features++;
		int size = 0;
		labels[ start ] = num_features;
		stack.push_back( start );
		while ( !stack.empty( ) ) {
			int idx = stack.back( );
			stack.pop_back( );
			size++;
			int r = idx / cols, c = idx % cols;
			const int dr[ 4 ] = { -1, 1, 0, 0 };
			const int dc[ 4 ] = { 0, 0, -1, 1 };
			for ( int k = 0; k < 4; ++k ) {
				int nr = r + dr[ k ], nc = c + dc[ k ];
				if ( nr < 0 || nr >= rows || nc < 0 || nc >= cols )
					continue;
				int nidx = nr * cols + nc;
				if ( mask[ nidx ] && labels[ nidx ] == 0 ) {
					labels[ nidx ] = num_features;
					stack.push_back( nidx );
				}
			}
		}
		sizes.push_back( size );
	}
	if ( num_features <= 1 )
		return;

	int max_label = 1;
	for ( int i = 1; i < num_features; ++i ) {
		if ( sizes[ i ] > sizes[ max_label - 1 ] )
			max_label = i + 1;
	}
	int max_size = sizes[ max_label - 1 ];
	for ( int i = 1; i <= num_features; ++i ) {
		if ( sizes[ i - 1 ] < max_size * keep_ratio ) {
			for ( int idx = 0; idx < total; ++idx ) {
				if ( labels[ idx ] == i )
					mask[ idx ] = 0;
			}
		}
	}
}

struct point_cloud_reconstructor {
	double depth_scale = 50.0;
	int subsample_step = 1;
	double threshold = 0.05;
	bool remove_star_outliers = true;

	auto reconstruct( const image& rgb, const image& depth, point_cloud& out ) const -> void
	{
		auto processed_rgb = rgb;
		if ( remove_star_outliers )
			processed_rgb = filter_stars( rgb ).first;

		auto gray = to_grayscale( processed_rgb );
		int h = gray.height;
		int w = gray.width;
		int step = std::max( 1, subsample_step );

		out.points.clear( );
		out.colors.clear( );
		out.species_ids.clear( );

		for ( int row = 0; row < h; row += step ) {
			for ( int col = 0; col < w; col += step ) {
				float g = gray.at( row, col );
				float d = depth.at( row, col );
				if ( !( g > threshold || d > threshold ) )
					continue;
				float x = ( float )col - ( float )w / 2.0f;
				float y = -( ( float )row - ( float )h / 2.0f );
				float z = ( d - 0.5f ) * ( float )depth_scale;
				out.points.push_back( { x, y, z } );
				out.colors.push_back( processed_rgb.at( row, col, 0 ) );
				out.colors.push_back( processed_rgb.at( row, col, 1 ) );
				out.colors.push_back( processed_rgb.at( row, col, 2 ) );
			}
		}
	}
};

struct mesh_reconstructor {
	double depth_scale = 40.0;
	double resolution_scale = 0.5;
	int smooth_iterations = 15;
	bool double_sided = true;
	double threshold = 0.03;
	bool remove_star_outliers = true;
	bool close_mesh = true;
	bool taper_edges = true;

	auto reconstruct( const image& rgb, const image& depth, mesh& out ) const -> void
	{
		int h = depth.height;
		int w = depth.width;
		double scale = std::clamp( resolution_scale, 0.1, 1.0 );
		int target_w = std::max( 16, ( int )( w * scale ) );
		int target_h = std::max( 16, ( int )( h * scale ) );

		auto resized_rgb = resize_image( rgb, target_w, target_h );
		auto resized_depth = resize_image( depth, target_w, target_h );

		image working_depth = resized_depth;
		image gray;
		if ( remove_star_outliers ) {
			auto starless_depth = median_filter( resized_depth, 5 );
			for ( size_t i = 0; i < working_depth.data.size( ); ++i )
				working_depth.data[ i ] = std::min( resized_depth.data[ i ], starless_depth.data[ i ] + 0.15f );
			auto clean_rgb = filter_stars( resized_rgb, 0.90, 5 ).first;
			gray = to_grayscale( clean_rgb );
		}
		else
			gray = to_grayscale( resized_rgb );

		image shaped_depth = working_depth;
		if ( taper_edges && threshold > 0.0 ) {
			for ( size_t i = 0; i < shaped_depth.data.size( ); ++i ) {
				auto taper = std::clamp( ( gray.data[ i ] - ( float )threshold * 0.4f ) / ( ( float )threshold * 1.6f ), 0.0f, 1.0f );
				taper = 0.5f * ( 1.0f - ( float )std::cos( 3.14159265358979323846 * taper ) );
				shaped_depth.data[ i ] = working_depth.data[ i ] * taper;
			}
		}

		auto x_coords = linspace( -target_w / 2.0, target_w / 2.0, target_w );
		auto y_coords = linspace( target_h / 2.0, -target_h / 2.0, target_h );
		auto num_cells_x = target_w - 1;
		auto num_cells_y = target_h - 1;

		mesh result;
		auto num_grid = ( size_t )target_w * target_h;
		result.points.resize( num_grid );
		result.rgb.resize( num_grid * 3 );
		auto z_half_scale = ( float )( depth_scale * 0.5 );
		for ( int y = 0; y < target_h; ++y ) {
			for ( int x = 0; x < target_w; ++x ) {
				size_t idx = ( size_t )y * target_w + x;
				float z_front = std::max( 0.0f, shaped_depth.at( y, x ) ) * z_half_scale;
				result.points[ idx ] = { x_coords[ x ], y_coords[ y ], z_front };
				for ( int c = 0; c < 3; ++c )
					result.rgb[ idx * 3 + c ] = ( uint8_t )std::lround( std::clamp( resized_rgb.at( y, x, c ), 0.0f, 1.0f ) * 255.0f );
			}
		}

		std::vector< uint8_t > quad_mask( ( size_t )num_cells_y * num_cells_x, 1 );
		if ( threshold > 0.0 ) {
			for ( int r = 0; r < num_cells_y; ++r ) {
				for ( int c = 0; c < num_cells_x; ++c ) {
					auto cell_flux = ( gray.at( r, c ) + gray.at( r + 1, c ) + gray.at( r, c + 1 ) + gray.at( r + 1, c + 1 ) ) * 0.25f;
					auto cell_depth = ( shaped_depth.at( r, c ) + shaped_depth.at( r + 1, c ) +
										shaped_depth.at( r, c + 1 ) + shaped_depth.at( r + 1, c + 1 ) ) * 0.25f;
					quad_mask[ ( size_t )r * num_cells_x + c ] = ( cell_flux > threshold || cell_depth > threshold ) ? 1 : 0;
				}
			}
			filter_largest_component( quad_mask, num_cells_y, num_cells_x );
			bool any = false;
			for ( auto v : quad_mask ) {
				if ( v ) {
					any = true;
					break;
				}
			}
			if ( !any )
				std::fill( quad_mask.begin( ), quad_mask.end( ), 1 );
		}

		auto v00 = [ & ]( int r, int c ) { return r * target_w + c; };
		auto v01 = [ & ]( int r, int c ) { return r * target_w + c + 1; };
		auto v10 = [ & ]( int r, int c ) { return ( r + 1 ) * target_w + c; };
		auto v11 = [ & ]( int r, int c ) { return ( r + 1 ) * target_w + c + 1; };

		for ( int r = 0; r < num_cells_y; ++r ) {
			for ( int c = 0; c < num_cells_x; ++c ) {
				if ( !quad_mask[ ( size_t )r * num_cells_x + c ] )
					continue;
				int a = v00( r, c ), b = v01( r, c ), d = v10( r, c ), e = v11( r, c );
				result.triangles.insert( result.triangles.end( ), { a, d, b, b, d, e } );
			}
		}

		if ( double_sided ) {
			auto offset = ( int )num_grid;
			result.points.resize( num_grid * 2 );
			result.rgb.resize( num_grid * 2 * 3 );
			for ( size_t i = 0; i < num_grid; ++i ) {
				auto p = result.points[ i ];
				p.z = -p.z;
				result.points[ num_grid + i ] = p;
				for ( int c = 0; c < 3; ++c )
					result.rgb[ ( num_grid + i ) * 3 + c ] = result.rgb[ i * 3 + c ];
			}
			for ( int r = 0; r < num_cells_y; ++r ) {
				for ( int c = 0; c < num_cells_x; ++c ) {
					if ( !quad_mask[ ( size_t )r * num_cells_x + c ] )
						continue;
					int a = v00( r, c ) + offset, b = v01( r, c ) + offset;
					int d = v10( r, c ) + offset, e = v11( r, c ) + offset;
					result.triangles.insert( result.triangles.end( ), { a, b, d, b, e, d } );
				}
			}

			if ( close_mesh ) {
				for ( int r = 0; r < num_cells_y; ++r ) {
					for ( int c = 0; c < num_cells_x; ++c ) {
						if ( !quad_mask[ ( size_t )r * num_cells_x + c ] )
							continue;
						int a = v00( r, c ), b = v01( r, c ), d = v10( r, c ), e = v11( r, c );
						bool top = ( r == 0 ) || !quad_mask[ ( size_t )( r - 1 ) * num_cells_x + c ];
						bool bot = ( r == num_cells_y - 1 ) || !quad_mask[ ( size_t )( r + 1 ) * num_cells_x + c ];
						bool left = ( c == 0 ) || !quad_mask[ ( size_t )r * num_cells_x + ( c - 1 ) ];
						bool right = ( c == num_cells_x - 1 ) || !quad_mask[ ( size_t )r * num_cells_x + ( c + 1 ) ];

						auto add_wall = [ & ]( int e0, int e1 ) {
							result.triangles.insert( result.triangles.end( ),
								{ e0, e1, e1 + offset, e0, e1 + offset, e0 + offset } );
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
			}
		}

		taubin_smooth( result, smooth_iterations );
		compute_normals( result );
		out = std::move( result );
	}
};

struct volume_reconstructor {
	int depth_layers = 48;
	double thickness_factor = 1.0;
	double gaussian_sigma = 1.8;
	double resolution_scale = 0.5;

	auto reconstruct( const image& rgb, const image& depth, volume& out ) const -> void
	{
		int d = std::max( 8, depth_layers );
		auto scale = std::clamp( resolution_scale, 0.1, 1.0 );
		int target_w = std::max( 16, ( int )( depth.width * scale ) );
		int target_h = std::max( 16, ( int )( depth.height * scale ) );

		auto resized_rgb = resize_image( rgb, target_w, target_h );
		auto resized_depth = resize_image( depth, target_w, target_h );
		auto gray = to_grayscale( resized_rgb );

		volume vol( target_w, target_h, d );
		vol.origin = { -target_w / 2.0f, -target_h / 2.0f, -d / 2.0f };
		vol.spacing = { 1, 1, 1 };

		auto sigma_sq = ( float )( ( gaussian_sigma / ( double )d ) * ( gaussian_sigma / ( double )d ) );
		for ( int z = 0; z < d; ++z ) {
			float z_idx = d > 1 ? ( float )z / ( float )( d - 1 ) : 0.0f;
			for ( int y = 0; y < target_h; ++y ) {
				for ( int x = 0; x < target_w; ++x ) {
					auto dist_sq = ( z_idx - resized_depth.at( y, x ) ) * ( z_idx - resized_depth.at( y, x ) );
					auto g = std::exp( -dist_sq / ( 2.0f * sigma_sq * ( float )thickness_factor ) );
					vol.at( x, y, z ) = gray.at( y, x ) * g;
				}
			}
		}
		out = std::move( vol );
	}
};

}  // namespace aether
