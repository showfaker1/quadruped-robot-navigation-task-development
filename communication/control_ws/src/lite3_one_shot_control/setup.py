from setuptools import setup
package_name = 'lite3_one_shot_control'
setup(name=package_name, version='0.1.0', packages=[package_name],
 data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]), ('share/' + package_name, ['package.xml'])],
 install_requires=['setuptools'], zip_safe=True, maintainer='student', maintainer_email='student@example.invalid', description='Explicit one-shot control prototype', license='Apache-2.0', entry_points={'console_scripts':['controller = lite3_one_shot_control.controller:main']})
