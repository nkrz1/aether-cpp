#pragma once
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <onnxruntime_cxx_api.h>

#include "config.h"
#include "image.h"
#include "types.h"

namespace aether {

inline auto normalize_depth( image depth, bool invert = false ) -> image
{
	float d_min = depth.data[ 0 ], d_max = depth.data[ 0 ];
	for ( float v : depth.data ) {
		d_min = std::min( d_min, v );
		d_max = std::max( d_max, v );
	}
	image out( depth.width, depth.height, 1 );
	if ( d_max - d_min > 1e-8f ) {
		for ( size_t i = 0; i < depth.data.size( ); ++i )
			out.data[ i ] = ( depth.data[ i ] - d_min ) / ( d_max - d_min );
	}
	if ( invert ) {
		for ( float& v : out.data )
			v = 1.0f - v;
	}
	return out;
}

struct depth_estimator {
	virtual ~depth_estimator( ) = default;
	virtual auto estimate( const image& rgb ) -> image = 0;
};

struct astronomical_depth_estimator : depth_estimator {
	double radial_weight = 0.5;
	double power = 1.4;

	astronomical_depth_estimator( ) = default;

	astronomical_depth_estimator( double radial_weight_, double power_ )
		: radial_weight( radial_weight_ ), power( power_ ) { }

	auto estimate( const image& rgb ) -> image override
	{
		auto gray = to_grayscale( rgb );
		int h = gray.height;
		int w = gray.width;

		auto thresh = ( float )percentile( gray.data, 70.0 );
		double sum_w = 0.0, sum_y = 0.0, sum_x = 0.0;
		for ( int y = 0; y < h; ++y ) {
			for ( int x = 0; x < w; ++x ) {
				float v = gray.at( y, x );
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

		image shell_depth( w, h, 1 );
		float max_shell = 0.0f;
		for ( int y = 0; y < h; ++y ) {
			double yy = ( y - cy ) / ( h / 2.0 );
			for ( int x = 0; x < w; ++x ) {
				double xx = ( x - cx ) / ( w / 2.0 );
				double radius = std::sqrt( xx * xx + yy * yy );
				float v = ( float )std::sqrt( std::max( 0.0, 1.2 * 1.2 - radius * radius ) );
				shell_depth.at( y, x ) = v;
				max_shell = std::max( max_shell, v );
			}
		}
		if ( max_shell > 0.0f ) {
			for ( float& v : shell_depth.data )
				v /= max_shell;
		}

		auto smooth_gas = gaussian_filter( gray, std::max( h, w ) * 0.02 );
		image out( w, h, 1 );
		for ( size_t i = 0; i < gray.pixel_count( ); ++i ) {
			auto lum = ( float )std::pow( std::clamp( smooth_gas.data[ i ], 0.0f, 1.0f ), ( float )power );
			auto radial = ( 1.0f - ( float )radial_weight ) * lum +
						  ( float )radial_weight * ( shell_depth.data[ i ] * lum );
			auto detail_gas = gray.data[ i ] - smooth_gas.data[ i ];
			out.data[ i ] = radial + 0.3f * detail_gas;
		}
		return normalize_depth( out );
	}
};

struct midas_depth_estimator : depth_estimator {
	std::string model_path;
	Ort::Env env{ ORT_LOGGING_LEVEL_WARNING, "aether" };
	std::unique_ptr< Ort::Session > session;
	std::string input_name;
	std::string output_name;

	explicit midas_depth_estimator( const std::string& path ) : model_path( path )
	{
		Ort::SessionOptions opts;
		opts.SetIntraOpNumThreads( 4 );
		opts.SetGraphOptimizationLevel( GraphOptimizationLevel::ORT_ENABLE_ALL );
		auto wpath = std::filesystem::path( path ).wstring( );
		session = std::make_unique< Ort::Session >( env, wpath.c_str( ), opts );

		Ort::AllocatorWithDefaultOptions alloc;
		auto in_name = session->GetInputNameAllocated( 0, alloc );
		auto out_name = session->GetOutputNameAllocated( 0, alloc );
		input_name = in_name.get( );
		output_name = out_name.get( );
	}

	auto estimate( const image& rgb ) -> image override
	{
		const int net_size = 256;
		auto resized = resize_image( rgb, net_size, net_size );

		std::vector< float > input( ( size_t )3 * net_size * net_size );
		for ( int c = 0; c < 3; ++c ) {
			for ( int y = 0; y < net_size; ++y ) {
				for ( int x = 0; x < net_size; ++x )
					input[ ( ( size_t )c * net_size + y ) * net_size + x ] = resized.at( y, x, c );
			}
		}

		auto mem_info = Ort::MemoryInfo::CreateCpu( OrtArenaAllocator, OrtMemTypeDefault );
		std::array< int64_t, 4 > shape{ 1, 3, net_size, net_size };
		auto tensor = Ort::Value::CreateTensor< float >(
			mem_info, input.data( ), input.size( ), shape.data( ), shape.size( ) );

		const char* in_names[ ] = { input_name.c_str( ) };
		const char* out_names[ ] = { output_name.c_str( ) };
		auto outputs = session->Run( Ort::RunOptions{ nullptr }, in_names, &tensor, 1, out_names, 1 );
		if ( outputs.empty( ) )
			throw std::runtime_error( "MiDaS ONNX: empty output" );

		auto info = outputs[ 0 ].GetTensorTypeAndShapeInfo( );
		auto count = info.GetElementCount( );
		auto* raw = outputs[ 0 ].GetTensorData< float >( );
		auto out_shape = info.GetShape( );

		int out_h = net_size, out_w = net_size;
		if ( out_shape.size( ) >= 2 && out_shape[ out_shape.size( ) - 2 ] > 0 && out_shape[ out_shape.size( ) - 1 ] > 0 ) {
			out_h = ( int )out_shape[ out_shape.size( ) - 2 ];
			out_w = ( int )out_shape[ out_shape.size( ) - 1 ];
		}
		if ( ( size_t )out_h * out_w != count ) {
			out_h = net_size;
			out_w = net_size;
		}

		image raw_depth( out_w, out_h, 1 );
		for ( size_t i = 0; i < count && i < raw_depth.data.size( ); ++i )
			raw_depth.data[ i ] = raw[ i ];

		auto resized_depth = resize_image( raw_depth, rgb.width, rgb.height );
		return normalize_depth( resized_depth );
	}
};

struct hybrid_depth_estimator : depth_estimator {
	double astro_weight = 0.4;
	astronomical_depth_estimator astro;
	std::unique_ptr< midas_depth_estimator > nn;

	hybrid_depth_estimator( double astro_weight_, double radial_weight_, double power_ )
		: astro_weight( astro_weight_ ), astro( radial_weight_, power_ )
	{
		auto path = find_midas_model_path( );
		if ( path.empty( ) ) {
			std::cerr << "[aether] MiDaS ONNX not found; using astronomical depth only.\n";
			return;
		}
		try {
			nn = std::make_unique< midas_depth_estimator >( path );
		}
		catch ( const std::exception& e ) {
			std::cerr << "[aether] MiDaS ONNX failed to load (" << e.what( ) << "); using astronomical depth only.\n";
			nn.reset( );
		}
	}

	auto estimate( const image& rgb ) -> image override
	{
		auto astro_depth = astro.estimate( rgb );
		if ( !nn )
			return astro_depth;
		try {
			auto nn_depth = nn->estimate( rgb );
			image blended( rgb.width, rgb.height, 1 );
			for ( size_t i = 0; i < blended.data.size( ); ++i )
				blended.data[ i ] = ( float )( 1.0 - astro_weight ) * nn_depth.data[ i ] +
									( float )astro_weight * astro_depth.data[ i ];
			return normalize_depth( blended );
		}
		catch ( const std::exception& e ) {
			std::cerr << "[aether] MiDaS inference failed (" << e.what( ) << "); using astronomical depth only.\n";
			return astro_depth;
		}
	}
};

inline auto create_depth_estimator( const std::string& model_type, const std::string& device,
									double astro_weight = 0.4, double radial_weight = 0.5,
									double power = 1.4 ) -> std::unique_ptr< depth_estimator >
{
	( void )device;
	std::string m = model_type;
	for ( auto& c : m )
		c = ( char )std::tolower( ( unsigned char )c );

	if ( m == "astronomical" )
		return std::make_unique< astronomical_depth_estimator >( radial_weight, power );
	if ( m == "hybrid" )
		return std::make_unique< hybrid_depth_estimator >( astro_weight, radial_weight, power );
	if ( m == "midas_small" || m == "dpt_hybrid" || m == "dpt_large" ) {
		auto path = find_midas_model_path( );
		if ( path.empty( ) )
			throw std::runtime_error( "ONNX model not found. Put midas_v21_small_256.onnx in models/ or set AETHER_MIDAS_ONNX." );
		return std::make_unique< midas_depth_estimator >( path );
	}
	throw std::runtime_error( "Unknown depth model type: " + model_type );
}

}  // namespace aether
