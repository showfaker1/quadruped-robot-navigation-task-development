from setuptools import setup
package_name = 'lite3_passive_status'
setup(name=package_name, version='0.1.0', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                  ('share/' + package_name, ['package.xml'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='Lite3 student team', maintainer_email='student@example.com',
      description='Read-only Lite3 UDP packet observation exercise.', license='Apache-2.0',
      entry_points={'console_scripts': ['observer = lite3_passive_status.observer:main']})
