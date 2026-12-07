// A Tracy-enabled test run never exits through its static destructors, so it ends here once Catch has reported.

#ifdef TRACY_ENABLE
#	include <catch2/catch_session.hpp>

#	include <cstdio>
#	include <cstdlib>

int main(int a_argc, char* a_argv[])
{
	const int result = Catch::Session().run(a_argc, a_argv);
	std::fflush(stdout);
	std::fflush(stderr);
	std::_Exit(result);
}
#endif
