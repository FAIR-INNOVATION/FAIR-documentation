# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = 'FAIRINO Collaborative Robot User Manual'
copyright = '2022-2026, Fairino (Suzhou) Robot Technology Co.,Ltd.'
author = 'Fairino (Suzhou) Robot Technology Co.,Ltd.'
release = '4.0.3'

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = [
    'myst_parser',
    'sphinx.ext.autodoc',
    'sphinx.ext.viewcode',
    'sphinx_design',
]

templates_path = ['_templates']
exclude_patterns = []
language = 'en'
locale_dirs = ['locale/']  # 设置本地化数据目录

# 注：在生成html的时候这句话要注释
latex_engine = 'lualatex'

# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

html_theme = 'sphinx_rtd_theme'
html_static_path = ['_static']
html_css_files = ["custom.css"]
html_logo = "_static/logo.svg"
html_theme_options = {
    "logo_only": True,
    # "display_version": False
}

latex_elements = {
    'preamble': r'''
    \addto\captionsenglish{\renewcommand{\chaptername}{}}
    \usepackage[UTF8, scheme = plain]{ctex}
    \setlength{\headheight}{12.1pt}
    ''',
}