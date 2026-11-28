第一步做的是对CMakeLists.txt和package.xml的修改，
	我在这里查看了catkin_make的报错并询问了ai了解了这两个文件中声明（find和依赖）文件时的一致性（此次任务在两个文件中都声明了4个文件）以及声明文件时的规则（包括	用什么语句find_package、<build_depend>、<exec_depend>，要声明什么文件）
	根据README了解
		source是告诉操作系统有这个文件
		package.xml与CMakeLists.txt，联合完成catkin_make编译，前者声明依赖包，后者指导编译
			【find_package(...) 找依赖、add_executable(...) 生成可执行文件、target_link_libraries(...) 链接库】
		ros文件层级：
			ws老生常谈，source,build(编译中间的）,devel(编译好的结果）,install(安装空间，.h)
					这次经搜索又得知，install是要另创建的，好处是让他人一目了然，而且不需要去src执行操作，他是打包好的成品，我认为它在进行多分块任务时十分必要
			package，是src下的，需要包含package.xml 和 CMakeLists.txt
		节点
			可执行程序，即flight_node.cpp等，这次使用.launch对它进行了启动
		topic&message
				交流信息，如时间，飞控状态，感应器等data,还要通过rate(20)保证与无人机的联系不让他坠机））））
第二步做的是flight_node.cpp的修改，
	根据readme和ai帮助，我修改了发消息频率，通信名，以及那些非常基础的常量数字；
第三步就是起模拟和节点
	这里周旋许久，终于知道setup.zsh在两个终端都要声明。这个小故事十分的有教育意义，使我加强了source概念。

表白嘉豪哥哥❤❤❤
